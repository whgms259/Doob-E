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

from .label_parser import (
    DEFAULT_LABEL_SCHEMA,
    make_detection_id,
    parse_detection_label,
)
from .obb_utils import normalize_grasp_yaw_deg
from .yolo_detector import extract_yolo_detections


# ---------------------------------------------------------------------------
# Default config — same defaults as server.py for behavioural equivalence
# ---------------------------------------------------------------------------

LOCAL_YOLO_MODEL_PATH = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "models", "best.pt")
)
DEFAULT_YOLO_MODEL_PATH = (
    LOCAL_YOLO_MODEL_PATH
    if os.path.exists(LOCAL_YOLO_MODEL_PATH)
    else os.path.expanduser("~/.config/Ultralytics/yoloe-26l-seg.pt")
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
        self.yolo_fps = float(os.environ.get("ROBOT_YOLO_FPS", "5"))
        # Inference thresholds — ultralytics defaults: conf=0.25, iou=0.7.
        # 인식률 낮은 클래스(예: 빨간 볼트)에 대응하려면 conf를 0.15~0.20으로 낮춰 시도.
        # 단, 일괄 적용이라 다른 클래스 false positive도 같이 늘어남에 유의.
        self.yolo_conf = float(os.environ.get("ROBOT_YOLO_CONF", "0.25"))
        self.yolo_iou = float(os.environ.get("ROBOT_YOLO_IOU", "0.7"))
        self.yolo_set_classes_env = os.environ.get("ROBOT_YOLO_SET_CLASSES", "auto")
        self.yolo_label_schema = os.environ.get(
            "ROBOT_YOLO_LABEL_SCHEMA",
            "sungyu_nut" if os.path.basename(self.yolo_model_path) == "best.pt" else DEFAULT_LABEL_SCHEMA,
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

        # ---- ROS I/O ----
        self.vision_pub = self.create_json_publisher("/vision/detected_objects")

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

        self.get_logger().info(
            f"vision_node ready — yolo={'on' if self.yolo_enabled else 'off'} "
            f"model={self.yolo_model_path} fps={self.yolo_fps} "
            f"conf={self.yolo_conf} iou={self.yolo_iou} "
            f"schema={self.yolo_label_schema} frame={self.coordinate_frame}"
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
            results = self.yolo_model(image, verbose=False, conf=self.yolo_conf, iou=self.yolo_iou)
        except Exception as exc:                       # noqa: BLE001
            self.get_logger().warning(f"YOLO inference failed: {exc}")
            return

        detections: List[Dict[str, Any]] = []
        for result in results:
            detections.extend(extract_yolo_detections(result))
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
        return record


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
