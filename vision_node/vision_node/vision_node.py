#!/usr/bin/env python3
"""VisionNode — RealSense → YOLO → ``/vision/detected_objects``.

Behaviour (preserved verbatim from ``robot_web/server.py``'s
``RobotWebBridge.setup_yolo`` / ``run_yolo_detection`` paths):

  1. Subscribe to RealSense color, depth and ``camera_info`` topics
  2. Decode color frame into a numpy BGR image; store latest depth frame and
     intrinsics in member state
  3. On a timer at ``ROBOT_YOLO_FPS`` Hz, run the YOLO model on the latest
     color frame
  4. For each detection: parse the class label, look up median depth at the
     bbox/OBB centre, unproject pixel + depth into camera-frame 3D using
     ``camera_info`` intrinsics, build the Interface 1 object dict
     (id / category / color / shape / confidence / bbox / pixel / depth_mm
     / coordinate_frame / coordinate_unit / coordinates / [grasp_yaw_offset_deg])
  5. Publish ``/vision/detected_objects`` (Interface 1 / INTERFACES.md §1)

The previous monolith *also* held the JPEG buffers for HTTP MJPEG streaming.
That responsibility belongs to ``web_bridge_node`` (Phase 1.5) — this node
only deals with detection. ``web_bridge`` will subscribe to ``/camera/*``
directly for its own MJPEG needs.

Configuration (env vars, all optional):
  ROBOT_YOLO_ENABLED         — 0/1 (default 1)
  ROBOT_YOLO_MODEL           — path to model weights (default best.pt next to this file)
  ROBOT_YOLO_FPS             — inference rate (default 5)
  ROBOT_YOLO_SET_CLASSES     — auto/0/1 — call model.set_classes (default auto: yoloe* models only)
  ROBOT_YOLO_LABEL_SCHEMA    — auto / sungyu_nut (default auto)
  ROBOT_COLOR_TOPIC          — color image topic
  ROBOT_DEPTH_TOPIC          — aligned-depth image topic
  ROBOT_CAMERA_INFO_TOPIC    — camera_info topic
  ROBOT_VISION_COORDINATE_FRAME — frame_id stamped on objects (default camera_depth_optical_frame)
  ROBOT_VISION_COORDINATE_UNIT  — coordinate unit (default mm)
"""
from __future__ import annotations

import os
import time
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from sensor_msgs.msg import CameraInfo, Image

from common.doobe_node import DoobENode

from .keypoint_utils import derive_tool_grasp
from .label_parser import (
    DEFAULT_LABEL_SCHEMA,
    make_detection_id,
    parse_detection_label,
)
from .obb_utils import normalize_grasp_yaw_deg
from .yolo_detector import bbox_containment, bbox_iou, extract_pose_detections, extract_yolo_detections


# ---------------------------------------------------------------------------
# Default config — same defaults as server.py for behavioural equivalence
# ---------------------------------------------------------------------------

_MODEL_DIR = os.path.join(os.path.dirname(__file__), "models")
LOCAL_OBB_MODEL_PATH = os.path.abspath(os.path.join(_MODEL_DIR, "obb_best.pt"))
LOCAL_POSE_MODEL_PATH = os.path.abspath(os.path.join(_MODEL_DIR, "pose_best.pt"))
# Legacy fallback: prior name was just "best.pt"
LOCAL_LEGACY_YOLO_MODEL_PATH = os.path.abspath(os.path.join(_MODEL_DIR, "best.pt"))

if os.path.exists(LOCAL_OBB_MODEL_PATH):
    DEFAULT_YOLO_MODEL_PATH = LOCAL_OBB_MODEL_PATH
elif os.path.exists(LOCAL_LEGACY_YOLO_MODEL_PATH):
    DEFAULT_YOLO_MODEL_PATH = LOCAL_LEGACY_YOLO_MODEL_PATH
else:
    DEFAULT_YOLO_MODEL_PATH = os.path.expanduser("~/.config/Ultralytics/yoloe-26l-seg.pt")

DEFAULT_POSE_MODEL_PATH = LOCAL_POSE_MODEL_PATH

# Pose keypoint visibility threshold — keypoints with confidence below this
# are treated as "not detected" by keypoint_utils.derive_tool_grasp.
POSE_KPT_VISIBILITY_THRESHOLD = float(
    os.environ.get("ROBOT_POSE_KPT_VISIBILITY_THRESHOLD", "0.5")
)

# IoU threshold for matching an OBB tool detection to a Pose tool detection.
# Above this value the two are treated as the same physical tool, and the
# pose model's keypoints are attached to the OBB record (which keeps its
# rotated bbox / angle).
POSE_OBB_IOU_THRESHOLD = float(
    os.environ.get("ROBOT_POSE_OBB_IOU_THRESHOLD", "0.3")
)

# YOLOE prompted classes — only used when set_classes is enabled (yoloe-26l-seg etc.)
YOLO_CLASSES = ["red bolt", "blue bolt", "green bolt", "yellow bolt"]


def _should_set_yolo_classes(set_classes_env: str, model_path: str) -> bool:
    """Match server.py's heuristic: explicit on/off override, else auto-detect by filename."""
    s = set_classes_env.lower()
    if s in {"1", "true", "yes", "on"}:
        return True
    if s in {"0", "false", "no", "off"}:
        return False
    return "yoloe" in os.path.basename(model_path).lower()


def _now_iso() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------

class VisionNode(DoobENode):
    def __init__(self) -> None:
        super().__init__("vision_node")

        # ---- config ----
        self.yolo_enabled = os.environ.get("ROBOT_YOLO_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
        self.yolo_model_path = os.environ.get("ROBOT_YOLO_MODEL", DEFAULT_YOLO_MODEL_PATH)
        self.pose_enabled = os.environ.get("ROBOT_POSE_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
        self.pose_model_path = os.environ.get("ROBOT_POSE_MODEL", DEFAULT_POSE_MODEL_PATH)
        self.yolo_fps = float(os.environ.get("ROBOT_YOLO_FPS", "5"))
        # Inference thresholds (ultralytics defaults: conf=0.25, iou=0.7).
        # 인식률 낮은 클래스(예: 빨간 볼트)에 conf 0.15~0.20으로 낮춰 시도 가능.
        # OBB·Pose 양쪽 모델에 같은 값 적용.
        self.yolo_conf = float(os.environ.get("ROBOT_YOLO_CONF", "0.25"))
        self.yolo_iou = float(os.environ.get("ROBOT_YOLO_IOU", "0.7"))
        # Phantom duplicate suppression (예외처리 #D): 학습 데이터에 잘린 도구 모습이
        # 포함돼 한 객체에 여러 bbox가 나오는 케이스 (예: 멍키 전체 + jaw 헤드만).
        # 작은 박스가 큰 박스에 X% 이상 포함되면 작은 쪽 drop. tool 카테고리 default —
        # nut/bolt는 작업대에 같은 종류 여러 개 가능하지만 80%+ 포함은 사실상 phantom.
        self.dedup_enabled = os.environ.get("ROBOT_VISION_DEDUP_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
        # default 0.7 — cross-class case에서 0.8보다 약간의 박스 어긋남도 잡음.
        # 같은 class containment는 보통 1.0에 가까우니 0.7→0.8 차이 영향 0.
        self.dedup_containment = float(os.environ.get("ROBOT_VISION_DEDUP_CONTAINMENT", "0.7"))
        self.dedup_tool_only = os.environ.get("ROBOT_VISION_DEDUP_TOOL_ONLY", "1").lower() not in {"0", "false", "no", "off"}
        # 예외처리 #A — HAND 감지 안전 정지 토글. false positive 다발 시 임시 비활성화 가능.
        # disabled면 hand_now 항상 False → /robot/safety publish 안 일어남 → motion 평소대로 진행.
        self.hand_safety_enabled = os.environ.get("ROBOT_HAND_SAFETY_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
        self.yolo_set_classes_env = os.environ.get("ROBOT_YOLO_SET_CLASSES", "auto")
        _model_basename = os.path.basename(self.yolo_model_path)
        self.yolo_label_schema = os.environ.get(
            "ROBOT_YOLO_LABEL_SCHEMA",
            "sungyu_nut" if _model_basename in {"best.pt", "obb_best.pt"} else DEFAULT_LABEL_SCHEMA,
        ).lower()

        self.color_topic = os.environ.get("ROBOT_COLOR_TOPIC", "/camera/camera/color/image_raw")
        self.depth_topic = os.environ.get("ROBOT_DEPTH_TOPIC", "/camera/camera/aligned_depth_to_color/image_raw")
        self.camera_info_topic = os.environ.get("ROBOT_CAMERA_INFO_TOPIC", "/camera/camera/color/camera_info")
        self.coordinate_frame = os.environ.get("ROBOT_VISION_COORDINATE_FRAME", "camera_depth_optical_frame")
        self.coordinate_unit = os.environ.get("ROBOT_VISION_COORDINATE_UNIT", "mm").lower()

        # ---- runtime state ----
        self.color_frame = None        # numpy BGR
        self.depth_frame = None        # numpy depth (uint16 mm or float)
        self.intrinsics: Optional[Dict[str, float]] = None
        self.yolo_model = None
        self.pose_model = None

        # ---- ROS I/O ----
        self.vision_pub = self.create_json_publisher("/vision/detected_objects")
        # Safety publisher (예외처리 #A) — HAND 클래스 감지 시 motion에 알림.
        # state change 시점에만 publish (매 frame 아님) — motion·UI 부담 ↓.
        self.safety_pub = self.create_json_publisher("/robot/safety")
        self.last_hand_detected: bool = False

        # Heavy imports deferred to instantiation so unit tests of helper
        # modules don't require cv_bridge / ultralytics installed.
        try:
            from cv_bridge import CvBridge
            self.bridge = CvBridge()
        except ImportError as exc:
            self.bridge = None
            self.get_logger().error(
                f"cv_bridge unavailable ({exc}); vision_node cannot decode camera frames"
            )

        if self.bridge is not None:
            self.create_subscription(Image, self.color_topic, self._on_color_image, 10)
            self.create_subscription(Image, self.depth_topic, self._on_depth_image, 10)
            self.create_subscription(CameraInfo, self.camera_info_topic, self._on_camera_info, 10)

        self._setup_yolo()
        self._setup_pose()

        self.get_logger().info(
            f"vision_node ready — yolo={'on' if self.yolo_enabled else 'off'} "
            f"model={self.yolo_model_path} fps={self.yolo_fps} "
            f"conf={self.yolo_conf} iou={self.yolo_iou} "
            f"schema={self.yolo_label_schema} frame={self.coordinate_frame} "
            f"pose={'on' if self.pose_model is not None else 'off'} "
            f"pose_model={self.pose_model_path}"
        )

    # ---- one-time setup --------------------------------------------------

    def _setup_yolo(self) -> None:
        if not self.yolo_enabled:
            self.get_logger().info("YOLO disabled by ROBOT_YOLO_ENABLED")
            return
        if self.bridge is None:
            self.get_logger().warning("YOLO requires cv_bridge — skipping inference setup")
            return
        if not os.path.exists(self.yolo_model_path):
            self.get_logger().warning(f"YOLO model not found: {self.yolo_model_path}")
            return
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            self.get_logger().warning(f"ultralytics unavailable ({exc}); YOLO disabled")
            return
        try:
            self.yolo_model = YOLO(self.yolo_model_path)
            if _should_set_yolo_classes(self.yolo_set_classes_env, self.yolo_model_path):
                self.yolo_model.set_classes(YOLO_CLASSES)
                self.get_logger().info(f"YOLO text classes: {YOLO_CLASSES}")
            period = 1.0 / max(self.yolo_fps, 0.1)
            self.create_timer(period, self._run_yolo_detection)
            self.get_logger().info(f"YOLO model loaded: {self.yolo_model_path}")
        except Exception as exc:                       # noqa: BLE001
            self.yolo_model = None
            self.get_logger().warning(f"YOLO load failed: {exc}")

    def _setup_pose(self) -> None:
        """Load the pose (keypoint) model alongside the OBB detector.

        Pose is the authoritative source for tools (Box-end, Driver, Hammer,
        Monkey, Pliers) — it gives keypoints which we use to compute a
        keypoint-derived grasp point and orientation. OBB tool detections are
        suppressed in ``_run_yolo_detection`` when pose is active to avoid
        duplicates.
        """
        if not self.pose_enabled:
            self.get_logger().info("Pose disabled by ROBOT_POSE_ENABLED")
            return
        if not os.path.exists(self.pose_model_path):
            self.get_logger().warning(f"Pose model not found: {self.pose_model_path}")
            return
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            self.get_logger().warning(f"ultralytics unavailable ({exc}); pose disabled")
            return
        try:
            self.pose_model = YOLO(self.pose_model_path)
            self.get_logger().info(f"Pose model loaded: {self.pose_model_path}")
        except Exception as exc:                       # noqa: BLE001
            self.pose_model = None
            self.get_logger().warning(f"Pose load failed: {exc}")

    # ---- ROS callbacks ---------------------------------------------------

    def _on_camera_info(self, msg: CameraInfo) -> None:
        self.intrinsics = {
            "fx": msg.k[0],
            "fy": msg.k[4],
            "ppx": msg.k[2],
            "ppy": msg.k[5],
        }

    def _on_color_image(self, msg: Image) -> None:
        if self.bridge is None:
            return
        try:
            self.color_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:                       # noqa: BLE001
            self.get_logger().warning(f"color image conversion failed: {exc}")

    def _on_depth_image(self, msg: Image) -> None:
        if self.bridge is None:
            return
        try:
            self.depth_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception as exc:                       # noqa: BLE001
            self.get_logger().warning(f"depth image conversion failed: {exc}")

    # ---- 3D geometry -----------------------------------------------------

    def _depth_at(self, x: int, y: int) -> Optional[float]:
        """Median depth (mm) in a small patch around (x,y); None if no valid samples."""
        import numpy as np
        if self.depth_frame is None:
            return None
        h, w = self.depth_frame.shape[:2]
        for radius in (2, 5, 10, 20):
            x1, y1 = max(0, x - radius), max(0, y - radius)
            x2, y2 = min(w, x + radius + 1), min(h, y + radius + 1)
            patch = self.depth_frame[y1:y2, x1:x2]
            valid = patch[patch > 0]
            if len(valid) >= 5:
                return float(np.median(valid))
        return None

    def _pixel_to_3d(self, x: int, y: int, z_mm: float) -> Optional[Tuple[float, float, float]]:
        """Unproject pixel (px) + depth (mm) into camera-frame 3D (mm)."""
        if self.intrinsics is None:
            return None
        x_mm = (x - self.intrinsics["ppx"]) * z_mm / self.intrinsics["fx"]
        y_mm = (y - self.intrinsics["ppy"]) * z_mm / self.intrinsics["fy"]
        return x_mm, y_mm, z_mm

    # ---- YOLO timer loop -------------------------------------------------

    def _run_yolo_detection(self) -> None:
        if self.yolo_model is None or self.color_frame is None:
            return
        try:
            image = self.color_frame.copy()
            height, width = image.shape[:2]
            obb_results = self.yolo_model(image, verbose=False, conf=self.yolo_conf, iou=self.yolo_iou)
            pose_results = (
                self.pose_model(image, verbose=False, conf=self.yolo_conf, iou=self.yolo_iou)
                if self.pose_model is not None else []
            )
        except Exception as exc:                       # noqa: BLE001
            self.get_logger().warning(f"YOLO inference failed: {exc}")
            return

        # OBB detections — kept for ALL classes (incl. tools). The OBB model
        # is authoritative for classification + position + rotated bbox.
        obb_detections: List[Dict[str, Any]] = []
        for result in obb_results:
            obb_detections.extend(extract_yolo_detections(result))

        # HAND 감지 (예외처리 #A): label_parser가 is_hand=True로 표시한 detection 검사.
        # state 전환(나타남↔사라짐) 시점에만 /robot/safety publish — 매 frame X.
        # hand_safety_enabled=False면 강제 False → publish 0, motion 평소대로 진행.
        hand_now = self.hand_safety_enabled and any(
            parse_detection_label(d.get("class_name")).get("is_hand")
            for d in obb_detections
        )
        if hand_now != self.last_hand_detected:
            self._publish_safety(hand_now)
            self.last_hand_detected = hand_now

        # Phantom duplicate suppression — 같은 class 안에서 작은 박스가 큰 박스에
        # 80%+ 포함되면 drop. 학습 데이터의 잘린 도구 모습으로 인한 중복 제거.
        obb_detections = self._dedup_phantom(obb_detections)

        # Pose detections — tools only, with keypoints attached.
        pose_detections: List[Dict[str, Any]] = []
        for result in pose_results:
            pose_detections.extend(extract_pose_detections(result))

        # Merge: for each OBB tool, find the matching pose tool by class
        # name + IoU. When matched, attach pose keypoints to the OBB record
        # so it carries both rotated bbox (OBB) and direction (keypoints).
        # Pose detections that don't match any OBB are kept as-is — pose
        # found a tool the OBB missed; better to publish than lose it.
        obb_detections, unmatched_pose = self._merge_pose_into_obb(
            obb_detections, pose_detections
        )

        detections = obb_detections + unmatched_pose
        detections.sort(key=lambda item: (item["class_name"], item["x1"], item["y1"]))

        objects: List[Dict[str, Any]] = []
        class_counts: Dict[str, int] = {}
        for detection in detections:
            obj = self._build_object_record(detection, class_counts)
            if obj is not None:
                objects.append(obj)

        payload = {
            "topic": "/vision/detected_objects",
            "timestamp": _now_iso(),
            "frame_id": self.coordinate_frame,
            "coordinate_frame": self.coordinate_frame,
            "coordinate_unit": self.coordinate_unit,
            "image_width": width,
            "image_height": height,
            "total_count": len(objects),
            "objects": objects,
        }
        self.publish_json(self.vision_pub, payload)

    @staticmethod
    def _is_tool_class(cls_name: Optional[str]) -> bool:
        """True iff the OBB class label matches one of the 5 pose-model tools."""
        parsed = parse_detection_label(cls_name)
        return parsed.get("category") == "tool"

    def _publish_safety(self, hand_detected: bool) -> None:
        """HAND 감지 state 변경 시 /robot/safety publish."""
        from common.interfaces import SafetyEvent
        alerts = ["사람 손 감지 — 작업 일시정지"] if hand_detected else []
        event = SafetyEvent(
            hand_detected=hand_detected,
            alerts=alerts,
            source="vision",
        )
        self.publish_json(self.safety_pub, event.to_dict())
        self.get_logger().info(
            f"safety: hand_detected={'TRUE (정지)' if hand_detected else 'FALSE (해제)'}"
        )

    def _dedup_phantom(self, detections: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
        """같은 (또는 호환되는) class끼리 작은 박스가 큰 박스에 X% 이상 포함되면 drop.

        커버 케이스:
          1) Same class — 멍키 전체 + jaw 헤드만 잡힌 phantom (학습 잘림 데이터)
          2) Cross-class within tool category — 멍키 0.85 + driver 0.27 같은 false positive
             (둘 다 tool이라 같은 객체에 두 class 잡힘. confidence 낮은 쪽 drop)
        nut/bolt는 cross-class 검사 안 함 (다른 색의 nut가 같은 위치에 있을 일 없음).

        정렬 우선순위: confidence 높은 것 먼저 keep — cross-class case에 정확.
        """
        if not self.dedup_enabled or len(detections) < 2:
            return detections
        # confidence 높은 것 먼저 — cross-class에서 신뢰성 높은 detection을 reference로
        sorted_d = sorted(detections, key=lambda d: -float(d.get("confidence") or 0))

        kept: List[Dict[str, Any]] = []
        for det in sorted_d:
            det_is_tool = self._is_tool_class(det.get("class_name"))
            if self.dedup_tool_only and not det_is_tool:
                kept.append(det)
                continue
            phantom = False
            for kept_det in kept:
                kept_is_tool = self._is_tool_class(kept_det.get("class_name"))
                same_class = kept_det.get("class_name") == det.get("class_name")
                # 매칭 대상: same class always / cross-class는 둘 다 tool인 경우만.
                if not same_class and not (det_is_tool and kept_is_tool):
                    continue
                if self.dedup_tool_only and not kept_is_tool:
                    continue
                ratio = bbox_containment(det, kept_det)
                if ratio >= self.dedup_containment:
                    phantom = True
                    self.get_logger().info(
                        f"phantom dedup: drop {det.get('class_name')} "
                        f"(conf={float(det.get('confidence') or 0):.2f}) vs "
                        f"{kept_det.get('class_name')} "
                        f"(conf={float(kept_det.get('confidence') or 0):.2f}) "
                        f"containment={ratio:.2f}"
                    )
                    break
            if not phantom:
                kept.append(det)
        return kept

    @staticmethod
    def _normalize_tool_name(cls_name: Optional[str]) -> str:
        """Normalize a class label to the canonical tool name used by both models.

        Both OBB and pose datasets use names like ``Hammer``, ``Box-end``;
        ``parse_detection_label`` already maps these to ``hammer`` / ``box_end``
        etc. via ``SUNGYU_TOOL_NAMES``. Falling back to ``class_name`` (lowered)
        keeps the matcher robust to spelling drift between models.
        """
        parsed = parse_detection_label(cls_name)
        name = parsed.get("name") or cls_name or ""
        return str(name).strip().lower()

    def _merge_pose_into_obb(
        self,
        obb_detections: List[Dict[str, Any]],
        pose_detections: List[Dict[str, Any]],
    ) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]]]:
        """Attach pose keypoints to matching OBB tool records.

        Matching policy: same canonical tool name + IoU >= ``POSE_OBB_IOU_THRESHOLD``.
        Each pose detection can be consumed at most once (greedy best-IoU
        first). Returns ``(annotated_obb, unmatched_pose)`` so the caller
        can publish unmatched pose detections separately (covers the case
        where OBB missed a tool that pose caught).
        """
        if not pose_detections:
            return obb_detections, []

        # Track which pose detection indices are still available.
        used = [False] * len(pose_detections)
        annotated: List[Dict[str, Any]] = []

        # Iterate OBB tool detections sorted by confidence (highest first)
        # so the strongest detection gets first pick of pose matches.
        obb_indexed = list(enumerate(obb_detections))
        tool_obb = sorted(
            (i for i, d in obb_indexed if self._is_tool_class(d.get("class_name"))),
            key=lambda i: -float(obb_detections[i].get("confidence", 0.0)),
        )
        attached_for: Dict[int, Dict[str, Any]] = {}

        for i in tool_obb:
            od = obb_detections[i]
            od_name = self._normalize_tool_name(od.get("class_name"))
            best_iou = 0.0
            best_j = -1
            for j, pd in enumerate(pose_detections):
                if used[j]:
                    continue
                if self._normalize_tool_name(pd.get("class_name")) != od_name:
                    continue
                iou = bbox_iou(od, pd)
                if iou > best_iou:
                    best_iou = iou
                    best_j = j
            if best_j >= 0 and best_iou >= POSE_OBB_IOU_THRESHOLD:
                used[best_j] = True
                attached_for[i] = {
                    "keypoints": pose_detections[best_j].get("keypoints"),
                    "pose_iou": round(best_iou, 3),
                    "pose_confidence": round(
                        float(pose_detections[best_j].get("confidence", 0.0)), 4
                    ),
                }

        # Build the annotated OBB list in original order, attaching keypoints
        # where matched. Non-tool detections pass through untouched.
        for i, od in obb_indexed:
            extra = attached_for.get(i)
            if extra:
                annotated.append({**od, **extra})
            else:
                annotated.append(od)

        unmatched = [pd for j, pd in enumerate(pose_detections) if not used[j]]
        return annotated, unmatched

    def _build_object_record(
        self,
        detection: Dict[str, Any],
        class_counts: Dict[str, int],
    ) -> Optional[Dict[str, Any]]:
        cls_name = detection["class_name"]
        parsed = parse_detection_label(cls_name, label_schema=self.yolo_label_schema)
        if parsed.get("ignored"):
            return None

        x1 = detection["x1"]
        y1 = detection["y1"]
        x2 = detection["x2"]
        y2 = detection["y2"]
        cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
        z_mm = self._depth_at(cx, cy)
        if not z_mm:
            self.get_logger().warning(f"YOLO {cls_name} at ({cx},{cy}): no depth, dropping")
            return None
        coords = self._pixel_to_3d(cx, cy, z_mm)

        color_name = parsed.get("color")
        shape = parsed.get("shape")
        category = parsed.get("category")
        class_counts[cls_name] = class_counts.get(cls_name, 0) + 1
        object_id = make_detection_id(color_name, category, class_counts[cls_name], shape, parsed.get("name"))

        coordinates = {
            "x": round(coords[0], 1) if coords else cx,
            "y": round(coords[1], 1) if coords else cy,
            "z": round(coords[2], 1) if coords else (round(z_mm, 1) if z_mm else 0),
        }
        bbox: Dict[str, Any] = {
            "x_min": x1,
            "y_min": y1,
            "x_max": x2,
            "y_max": y2,
            "width": x2 - x1,
            "height": y2 - y1,
            "cx": cx,
            "cy": cy,
            "mode": detection["bbox_mode"],
        }
        if detection.get("obb_points"):
            bbox["points"] = detection["obb_points"]
        obb_angle_deg = detection.get("obb_angle_deg")
        if obb_angle_deg is not None:
            bbox["angle_deg"] = round(float(obb_angle_deg), 2)
        if detection.get("obb_w") is not None:
            bbox["obb_w"] = round(float(detection["obb_w"]), 1)
        if detection.get("obb_h") is not None:
            bbox["obb_h"] = round(float(detection["obb_h"]), 1)

        grasp_yaw_offset_deg = normalize_grasp_yaw_deg(
            obb_angle_deg, category, parsed.get("name") or cls_name
        )

        record: Dict[str, Any] = {
            "id": object_id,
            "category": category,
            "name": parsed.get("name") or cls_name,
            "class_name": cls_name,
            "color": color_name,
            "shape": shape,
            "confidence": round(detection["confidence"], 4),
            "bbox": bbox,
            "pixel": {"x": cx, "y": cy},
            "depth_mm": z_mm,
            "coordinate_frame": self.coordinate_frame,
            "coordinate_unit": self.coordinate_unit,
            "coordinates": coordinates,
        }
        if grasp_yaw_offset_deg is not None:
            record["grasp_yaw_offset_deg"] = grasp_yaw_offset_deg

        # ---- Pose-only fields: keypoints + grasp_coordinates + direction ----
        raw_kpts = detection.get("keypoints")
        if raw_kpts:
            record["keypoints"] = self._unproject_keypoints(raw_kpts, fallback_z=z_mm)
            self._attach_keypoint_grasp(record, parsed.get("name"), raw_kpts, fallback_z=z_mm)
        return record

    # ---- Keypoint helpers ------------------------------------------------

    def _unproject_keypoints(
        self,
        raw_kpts: List[Dict[str, Any]],
        fallback_z: float,
    ) -> List[Dict[str, Any]]:
        """Attach 3D camera-frame coordinates to each keypoint.

        Per-keypoint depth lookup with fallback to the bbox-center depth so a
        single missing depth pixel doesn't kill the whole detection.
        """
        out: List[Dict[str, Any]] = []
        for i, k in enumerate(raw_kpts):
            kx = float(k.get("x", 0.0))
            ky = float(k.get("y", 0.0))
            kv = float(k.get("v", 0.0))
            entry: Dict[str, Any] = {
                "index": i,
                "pixel": {"x": round(kx, 1), "y": round(ky, 1)},
                "v": round(kv, 4),
            }
            if kv >= POSE_KPT_VISIBILITY_THRESHOLD:
                px, py = int(round(kx)), int(round(ky))
                kz = self._depth_at(px, py) or fallback_z
                kcoords = self._pixel_to_3d(px, py, kz)
                if kcoords is not None:
                    entry["coordinates"] = {
                        "x": round(kcoords[0], 1),
                        "y": round(kcoords[1], 1),
                        "z": round(kcoords[2], 1),
                    }
                    entry["depth_mm"] = round(kz, 1)
            out.append(entry)
        return out

    def _attach_keypoint_grasp(
        self,
        record: Dict[str, Any],
        tool_name: Optional[str],
        raw_kpts: List[Dict[str, Any]],
        fallback_z: float,
    ) -> None:
        """Compute keypoint-derived grasp point + orientation; attach to record.

        Keypoints below ``POSE_KPT_VISIBILITY_THRESHOLD`` are masked to v=0
        so ``derive_tool_grasp`` treats them as missing (caller falls back
        to bbox center automatically).
        """
        masked = [
            {
                "x": k.get("x", 0.0),
                "y": k.get("y", 0.0),
                "v": k.get("v", 0.0) if k.get("v", 0.0) >= POSE_KPT_VISIBILITY_THRESHOLD else 0,
            }
            for k in raw_kpts
        ]
        derived = derive_tool_grasp(tool_name, masked)
        if derived is None:
            return

        gp = derived["grasp_pixel"]
        sp = derived["direction_start_pixel"]
        ep = derived["direction_end_pixel"]

        # Unproject grasp point — fall back to bbox-center depth if needed.
        grasp_z = self._depth_at(int(round(gp["x"])), int(round(gp["y"]))) or fallback_z
        grasp_coords = self._pixel_to_3d(int(round(gp["x"])), int(round(gp["y"])), grasp_z)
        if grasp_coords is not None:
            record["grasp_coordinates"] = {
                "x": round(grasp_coords[0], 1),
                "y": round(grasp_coords[1], 1),
                "z": round(grasp_coords[2], 1),
            }
            record["grasp_pixel"] = gp
            record["grasp_depth_mm"] = round(grasp_z, 1)

        # Direction endpoints — depth fallback to grasp z so the vector lies
        # roughly in the workbench plane even if a single endpoint has no depth.
        start_z = self._depth_at(int(round(sp["x"])), int(round(sp["y"]))) or grasp_z
        end_z = self._depth_at(int(round(ep["x"])), int(round(ep["y"]))) or grasp_z
        start_cam = self._pixel_to_3d(int(round(sp["x"])), int(round(sp["y"])), start_z)
        end_cam = self._pixel_to_3d(int(round(ep["x"])), int(round(ep["y"])), end_z)

        direction: Dict[str, Any] = {
            "start_pixel": sp,
            "end_pixel": ep,
            "image_orientation_deg": derived["image_orientation_deg"],
        }
        if start_cam is not None:
            direction["start_camera"] = {
                "x": round(start_cam[0], 1),
                "y": round(start_cam[1], 1),
                "z": round(start_cam[2], 1),
            }
        if end_cam is not None:
            direction["end_camera"] = {
                "x": round(end_cam[0], 1),
                "y": round(end_cam[1], 1),
                "z": round(end_cam[2], 1),
            }
        record["keypoint_direction"] = direction


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
