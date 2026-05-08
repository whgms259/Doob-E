#!/usr/bin/env python3
"""
duck_practice.py

뎁스 카메라(RealSense)로 볼트·너트·공구를 인식하고
감지된 모든 물체를 순서대로 집어서 물건별 지정 슬롯에 내려놓는 단일-파일 구현.

드롭 위치(BIN_POSITIONS)는 실측 데이터 기반 하드코딩:
  볼트: R_Z_B / B_Z_B / G_Z_B
  너트: R_R_N / R_H_N / R_C_N / B_R_N / B_H_N / B_C_N / G_R_N / G_H_N / G_C_N
  공구: H(hammer) / B(box-end) / M(monkey) / P(plier) / D(driver)

환경변수(모두 선택):
  ROBOT_ID                  : 로봇 ID (기본 dsr01)
  ROBOT_MODEL               : 로봇 모델 (기본 m0609)
  ROBOT_YOLO_MODEL          : YOLO 가중치 경로
  ROBOT_YOLO_FPS            : 추론 주기 Hz (기본 5)
  ROBOT_GRIPPER_TO_CAMERA   : 캘리브레이션 .npy 경로
  ROBOT_SORT_VEL / ACC      : 이동 속도/가속도 (기본 30)
  ROBOT_SORT_PICK_VEL / ACC : 픽업 속도/가속도 (기본 12)
  ROBOT_SORT_PICK_DESCEND_MM: 하강 거리 mm (기본 -20)
  ROBOT_SORT_PICK_LIFT_MM   : 픽업 후 리프트 mm (기본 20)
  ROBOT_SORT_ORIGIN_POS     : 원점 포즈 6개 float, 콤마 구분
  ROBOT_DRY_RUN             : 1이면 실제 로봇 이동 생략 (기본 1)
  ROBOT_GRIPPER_NAME        : 그리퍼 이름 (기본 rg2)
  ROBOT_TOOLCHARGER_IP      : 툴체인저 IP (기본 192.168.1.1)
  ROBOT_TOOLCHARGER_PORT    : 툴체인저 포트 (기본 502)
  ROBOT_COLOR_TOPIC         : 컬러 이미지 토픽
  ROBOT_DEPTH_TOPIC         : 정렬된 뎁스 이미지 토픽
  ROBOT_CAMERA_INFO_TOPIC   : camera_info 토픽
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

# ─────────────────────────────────────────────────────────────────────────────
# 환경변수 설정
# ─────────────────────────────────────────────────────────────────────────────

ROBOT_ID    = os.environ.get("ROBOT_ID", "dsr01")
ROBOT_MODEL = os.environ.get("ROBOT_MODEL", "m0609")
DRY_RUN     = os.environ.get("ROBOT_DRY_RUN", "0").lower() not in {"0", "false", "no", "off"}

VELOCITY      = float(os.environ.get("ROBOT_SORT_VEL", "30.0"))
ACCEL         = float(os.environ.get("ROBOT_SORT_ACC", "30.0"))
PICK_VEL      = float(os.environ.get("ROBOT_SORT_PICK_VEL", "12.0"))
PICK_ACC      = float(os.environ.get("ROBOT_SORT_PICK_ACC", "12.0"))
DESCEND_MM    = float(os.environ.get("ROBOT_SORT_PICK_DESCEND_MM", "-20.0"))
LIFT_MM       = float(os.environ.get("ROBOT_SORT_PICK_LIFT_MM", "20.0"))
DROP_HIGH_MM  = float(os.environ.get("ROBOT_SORT_DROP_APPROACH_MM", "30.0"))

ORIGIN_POS = [float(v) for v in os.environ.get(
    "ROBOT_SORT_ORIGIN_POS", "459.99,-30.0,445.90,87.55,179.97,85.15"
).split(",")]

# ─────────────────────────────────────────────────────────────────────────────
# 물건별 드롭 위치 (x, y, z, a, b, c) — 실측 데이터 하드코딩
# 라벨 규칙: <색상코드>_<모양코드>_<종류코드>
#   색상: R=red, B=blue, G=green
#   모양: Z=없음(bolt), R=square, H=hexagon, C=cross
#   종류: B=bolt, N=nut
#   공구: H=hammer, B=box-end, M=monkey, P=plier, D=driver
# ─────────────────────────────────────────────────────────────────────────────
BIN_POSITIONS: Dict[str, List[float]] = {
    # ── 볼트 ────────────────────────────────────────────────────────────────
    "R_Z_B": [313.76, -372.89, 323.73, 128.51, 175.19, 132.70],
    "B_Z_B": [225.52, -374.68, 323.75, 128.51, 175.19, 132.70],
    "G_Z_B": [139.02, -374.82, 323.75, 128.52, 175.19, 132.71],
    # ── 너트 (red) ──────────────────────────────────────────────────────────
    "R_R_N": [313.76, -435.84, 323.79, 128.51, 175.20, 132.70],
    "R_H_N": [313.78, -499.58, 323.78, 128.53, 175.19, 132.71],
    "R_C_N": [313.73, -561.92, 323.89, 128.55, 175.20, 132.73],
    # ── 너트 (blue) ─────────────────────────────────────────────────────────
    "B_R_N": [225.53, -434.34, 323.74, 128.51, 175.19, 132.70],
    "B_H_N": [225.55, -505.03, 323.77, 128.52, 175.19, 132.71],
    "B_C_N": [225.53, -558.24, 323.75, 128.51, 175.19, 132.70],
    # ── 너트 (green) ────────────────────────────────────────────────────────
    "G_R_N": [139.07, -433.00, 323.74, 128.52, 175.19, 132.70],
    "G_H_N": [139.04, -497.05, 323.76, 128.52, 175.19, 132.71],
    "G_C_N": [139.04, -557.57, 323.76, 128.53, 175.19, 132.71],
    # ── 공구 ────────────────────────────────────────────────────────────────
    "H": [189.54, -177.61, 244.05,  90.35, 179.97,  90.20],  # hammer
    "B": [280.02, -200.02, 240.26,  89.71, 179.97,  89.55],  # box-end
    "M": [368.63, -195.02, 240.26,  88.94, 179.97,  88.79],  # monkey
    "P": [461.89, -177.79, 240.15,  90.12, 179.97,  89.97],  # plier
    "D": [540.94, -197.98, 240.14,  90.02, 179.97,  89.87],  # driver
}

_CALIB_DEFAULT = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "calibration", "T_gripper2camera.npy")
)
GRIPPER_TO_CAMERA_PATH = os.environ.get("ROBOT_GRIPPER_TO_CAMERA", _CALIB_DEFAULT)

_OBB_MODEL_DEFAULT = os.path.expanduser(
    "~/doobE/src/vision_duck/vision_duck/dobby6"
    "/train_obb_20260507_161000/weights/best.pt"
)
_POSE_MODEL_DEFAULT = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "dobby6/train_pose_20260508_153449/weights/best.pt"
)
YOLO_MODEL_PATH = os.environ.get("ROBOT_YOLO_MODEL", _OBB_MODEL_DEFAULT)
POSE_MODEL_PATH = os.environ.get("ROBOT_POSE_MODEL", _POSE_MODEL_DEFAULT)
YOLO_FPS = float(os.environ.get("ROBOT_YOLO_FPS", "5"))

COLOR_TOPIC  = os.environ.get("ROBOT_COLOR_TOPIC",  "/camera/camera/color/image_raw")
DEPTH_TOPIC  = os.environ.get("ROBOT_DEPTH_TOPIC",  "/camera/camera/aligned_depth_to_color/image_raw")
INFO_TOPIC   = os.environ.get("ROBOT_CAMERA_INFO_TOPIC", "/camera/camera/color/camera_info")

GRIPPER_NAME      = os.environ.get("ROBOT_GRIPPER_NAME", "rg2")
TOOLCHARGER_IP    = os.environ.get("ROBOT_TOOLCHARGER_IP", "192.168.1.1")
TOOLCHARGER_PORT  = os.environ.get("ROBOT_TOOLCHARGER_PORT", "502")

TARGET_CATEGORIES = {"bolt", "nut", "tool"}

# ─────────────────────────────────────────────────────────────────────────────
# 물건 → BIN_POSITIONS 라벨 변환 (robot_sort_node.py: build_item_label 인라인)
# ─────────────────────────────────────────────────────────────────────────────

_COLOR_TO_CODE = {"red": "R", "blue": "B", "green": "G"}
_SHAPE_TO_CODE = {"square": "R", "hexagon": "H", "cross": "C"}
_TOOL_TO_CODE  = {
    "hammer": "H", "box_end": "B", "box-end": "B",
    "box_end_wrench": "B", "wrench": "B",
    "monkey": "M", "monkey_wrench": "M",
    "plier": "P", "pliers": "P",
    "driver": "D", "screwdriver": "D",
}


def build_item_label(obj: Dict[str, Any]) -> Optional[str]:
    """감지된 물체 dict → BIN_POSITIONS 키 (예: 'R_Z_B', 'B_H_N', 'H')."""
    category = obj.get("category")
    color    = obj.get("color")
    shape    = obj.get("shape")
    color_code = _COLOR_TO_CODE.get(color)

    if category == "bolt" and color_code:
        return f"{color_code}_Z_B"
    if category == "nut" and color_code:
        shape_code = _SHAPE_TO_CODE.get(shape)
        if shape_code:
            return f"{color_code}_{shape_code}_N"
    if category == "tool":
        return _TOOL_TO_CODE.get(str(obj.get("name") or "").lower())
    return None


# ─────────────────────────────────────────────────────────────────────────────
# 라벨 파싱 (vision_node/label_parser.py 인라인)
# ─────────────────────────────────────────────────────────────────────────────

_COLOR_CODE  = {"R": "red",      "B": "blue",    "G": "green",   "Y": "yellow"}
_SHAPE_CODE  = {"T": "triangle", "R": "square",  "H": "hexagon", "C": "cross",  "Z": None}
_TYPE_CODE   = {"N": "nut",      "B": "bolt",    "T": "tool"}
_TOOL_NAME   = {
    "HAMMER": "hammer", "BOX-END": "box_end", "BOXEND": "box_end",
    "BOX_END": "box_end", "PLIERS": "plier", "PLIER": "plier",
    "DRIVER": "driver", "MONKEY": "monkey",
}
_COLOR_ALIAS = {
    "red":    ["red", "빨", "적"],
    "blue":   ["blue", "파", "청"],
    "green":  ["green", "녹", "초"],
    "yellow": ["yellow", "노", "황"],
}
_CAT_ALIAS = {
    "bolt": ["bolt", "볼트"],
    "nut":  ["nut",  "너트"],
    "tool": ["tool", "공구", "hammer", "wrench", "plier", "driver", "monkey"],
}


def parse_label(raw: str) -> Dict[str, Any]:
    """YOLO 클래스명 → {category, color, shape, name, ignored}"""
    if not raw:
        return {"ignored": True}
    upper = raw.upper().strip()
    head, _, tail = upper.partition("_")
    stripped = tail if head.isdigit() and tail else upper

    if stripped in {"HAND", "BACKGROUND"}:
        return {"ignored": True}

    if stripped in _TOOL_NAME:
        return {"ignored": False, "category": "tool", "color": None,
                "shape": None, "name": _TOOL_NAME[stripped]}

    parts = stripped.split("_")
    if len(parts) == 3:
        color    = _COLOR_CODE.get(parts[0])
        shape    = _SHAPE_CODE.get(parts[1])
        category = _TYPE_CODE.get(parts[2])
        if color and category and parts[1] in _SHAPE_CODE:
            return {"ignored": False, "category": category,
                    "color": color, "shape": shape, "name": f"{color} {category}"}
        return {"ignored": True}

    text = raw.lower().replace("_", " ").replace("-", " ")
    color    = next((c for c, aliases in _COLOR_ALIAS.items() if any(a in text for a in aliases)), None)
    category = next((c for c, aliases in _CAT_ALIAS.items()  if any(a in text for a in aliases)), None)
    return {"ignored": False, "category": category or "unknown",
            "color": color, "shape": None, "name": raw}


# ─────────────────────────────────────────────────────────────────────────────
# OBB yaw 계산 (vision_node/obb_utils.py 인라인)
# ─────────────────────────────────────────────────────────────────────────────

_OBB_CATEGORIES   = {"tool", "bolt"}
_OBB_FINGER_PERP  = True
_OBB_YAW_OFFSET   = 0.0
_OBB_MAX_DELTA    = 90.0


def obb_grasp_yaw(angle_deg: Optional[float], category: Optional[str]) -> Optional[float]:
    if angle_deg is None or category not in _OBB_CATEGORIES:
        return None
    yaw = float(angle_deg)
    if _OBB_FINGER_PERP:
        yaw += 90.0
    yaw += _OBB_YAW_OFFSET
    yaw = ((yaw + 90.0) % 180.0) - 90.0
    yaw = max(-_OBB_MAX_DELTA, min(_OBB_MAX_DELTA, yaw))
    return round(yaw, 2)


# ─────────────────────────────────────────────────────────────────────────────
# YOLO 결과 파싱 (vision_node/yolo_detector.py 인라인)
# ─────────────────────────────────────────────────────────────────────────────

def _scalar(v):
    return v.item() if hasattr(v, "item") else v

def _to_numpy(v):
    return v.detach().cpu().numpy() if hasattr(v, "detach") else v

def _cls_index(box) -> int:
    cls = box.cls
    if hasattr(cls, "__len__"):
        cls = cls[0]
    return int(_scalar(cls))

def _conf(box) -> float:
    c = box.conf
    if hasattr(c, "__len__"):
        c = c[0]
    return float(_scalar(c))


def extract_detections(result) -> List[Dict[str, Any]]:
    """YOLO Result 하나 → detection dict 목록"""
    out: List[Dict[str, Any]] = []

    boxes = getattr(result, "boxes", None)
    if boxes:
        for box in boxes:
            x1, y1, x2, y2 = (int(v) for v in _to_numpy(box.xyxy[0]))
            out.append({
                "class_name": result.names[_cls_index(box)],
                "x1": x1, "y1": y1, "x2": x2, "y2": y2,
                "confidence": _conf(box),
                "bbox_mode": "xyxy",
                "obb_angle_deg": None, "obb_points": None,
            })

    obb = getattr(result, "obb", None)
    if obb:
        for box in obb:
            pts = None
            angle_deg = None
            if hasattr(box, "xyxyxyxy"):
                pts = _to_numpy(box.xyxyxyxy[0]).reshape(-1, 2)
            if hasattr(box, "xywhr"):
                try:
                    xywhr = _to_numpy(box.xywhr[0])
                    angle_deg = math.degrees(float(xywhr[4]))
                except Exception:
                    pass
            if pts is not None:
                x1, y1 = pts.min(axis=0)
                x2, y2 = pts.max(axis=0)
                obb_pts = [{"x": round(float(x), 1), "y": round(float(y), 1)} for x, y in pts]
            else:
                x1, y1, x2, y2 = (float(v) for v in _to_numpy(box.xyxy[0]))
                obb_pts = None
            out.append({
                "class_name": result.names[_cls_index(box)],
                "x1": int(x1), "y1": int(y1), "x2": int(x2), "y2": int(y2),
                "confidence": _conf(box),
                "bbox_mode": "obb",
                "obb_angle_deg": angle_deg, "obb_points": obb_pts,
            })
    return out


# ─────────────────────────────────────────────────────────────────────────────
# Pose 키포인트 → grasp yaw (공구 거꾸로 집기 방지)
# ─────────────────────────────────────────────────────────────────────────────

def extract_pose_detections(result) -> List[Dict[str, Any]]:
    """Pose Result → [{class_name, x1,y1,x2,y2, keypoints[(x,y,conf),...]}]"""
    out: List[Dict[str, Any]] = []
    boxes = getattr(result, "boxes", None)
    kpts  = getattr(result, "keypoints", None)
    if boxes is None or kpts is None:
        return out
    kpts_data = _to_numpy(kpts.data)   # shape (N, K, 3)
    for i, box in enumerate(boxes):
        x1, y1, x2, y2 = (int(v) for v in _to_numpy(box.xyxy[0]))
        kp_list = [
            (float(kpts_data[i, k, 0]),
             float(kpts_data[i, k, 1]),
             float(kpts_data[i, k, 2]))
            for k in range(kpts_data.shape[1])
        ]
        out.append({
            "class_name": result.names[_cls_index(box)],
            "x1": x1, "y1": y1, "x2": x2, "y2": y2,
            "confidence": _conf(box),
            "keypoints": kp_list,
        })
    return out


def _iou(a: Dict, b: Dict) -> float:
    """두 bbox dict(x1,y1,x2,y2)의 IoU."""
    ix1 = max(a["x1"], b["x1"]); iy1 = max(a["y1"], b["y1"])
    ix2 = min(a["x2"], b["x2"]); iy2 = min(a["y2"], b["y2"])
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    if inter == 0:
        return 0.0
    area_a = (a["x2"] - a["x1"]) * (a["y2"] - a["y1"])
    area_b = (b["x2"] - b["x1"]) * (b["y2"] - b["y1"])
    return inter / (area_a + area_b - inter)


def pose_grasp_yaw(keypoints: List[Tuple[float, float, float]]) -> Optional[float]:
    """
    kp0→kp3 방향벡터로 공구의 grasp yaw를 결정한다.

    OBB는 방향 모호(θ == θ+180°)하므로 공구에는 사용하지 않는다.
    pose kp0→kp3 벡터가 항상 동일한 머리→손잡이 방향이므로
    이 각도로 그리퍼를 정렬하면 항상 같은 방향으로 집힌다.
    """
    if len(keypoints) < 4:
        return None
    kp0 = keypoints[0]
    kp3 = keypoints[3]
    if kp0[2] < 0.3 or kp3[2] < 0.3:  # visibility threshold
        return None
    dx = kp3[0] - kp0[0]
    dy = kp3[1] - kp0[1]
    if abs(dx) < 1e-3 and abs(dy) < 1e-3:
        return None

    # kp0→kp3 directed angle → 그리퍼 손가락을 공구 축에 수직으로 정렬
    yaw = math.degrees(math.atan2(dy, dx)) + 90.0
    # [-90, 90) 정규화
    yaw = ((yaw + 90.0) % 180.0) - 90.0
    return round(yaw, 2)


# ─────────────────────────────────────────────────────────────────────────────
# 좌표 변환 (common/coord_transform.py 인라인)
# ─────────────────────────────────────────────────────────────────────────────

def _scale(unit: str) -> float:
    u = str(unit or "mm").lower()
    if u in {"m", "meter", "meters"}:   return 1000.0
    if u in {"cm", "centimeter"}:       return 10.0
    return 1.0


def coords_to_mm(coords: Dict[str, float], unit: str = "mm") -> Dict[str, float]:
    s = _scale(unit)
    return {"x": float(coords["x"]) * s,
            "y": float(coords["y"]) * s,
            "z": float(coords["z"]) * s}


def camera_to_base(
    cam: Dict[str, float],
    robot_pose: List[float],
    calib_path: str,
    unit: str = "mm",
) -> Dict[str, float]:
    T_gc = np.load(calib_path)                               # gripper→camera (4×4)
    c_mm = coords_to_mm(cam, unit)
    p_cam = np.array([c_mm["x"], c_mm["y"], c_mm["z"], 1.0])
    x, y, z, rx, ry, rz = robot_pose
    R = Rotation.from_euler("ZYZ", [rx, ry, rz], degrees=True).as_matrix()
    T_bg = np.eye(4)
    T_bg[:3, :3] = R
    T_bg[:3, 3] = [x, y, z]
    p_base = T_bg @ T_gc @ p_cam
    return {"x": round(float(p_base[0]), 3),
            "y": round(float(p_base[1]), 3),
            "z": round(float(p_base[2]), 3)}


# ─────────────────────────────────────────────────────────────────────────────
# DSR API / Gripper 로더
# ─────────────────────────────────────────────────────────────────────────────

def load_dsr_api(node: Node):
    try:
        import DR_init
        DR_init.__dsr__id    = ROBOT_ID
        DR_init.__dsr__model = ROBOT_MODEL
        DR_init.__dsr__node  = node
        from DSR_ROBOT2 import DR_MV_MOD_REL, get_current_posx, movel, mwait
        from DR_common2 import posx
        return {"get_current_posx": get_current_posx, "movel": movel,
                "mwait": mwait, "posx": posx, "DR_MV_MOD_REL": DR_MV_MOD_REL}, None
    except Exception as exc:
        return None, str(exc)


def load_gripper():
    try:
        from robot_control.onrobot import RG
        return RG(GRIPPER_NAME, TOOLCHARGER_IP, TOOLCHARGER_PORT), None
    except Exception as exc:
        return None, str(exc)


# ─────────────────────────────────────────────────────────────────────────────
# 메인 노드
# ─────────────────────────────────────────────────────────────────────────────

class DuckPracticeNode(Node):
    """
    뎁스 카메라로 볼트·너트·공구를 감지하고,
    감지된 물체를 모두 집어서 BIN_POSITIONS의 물건별 슬롯에 내려놓는다.
    """

    def __init__(self) -> None:
        super().__init__("duck_practice_node")

        # ── vision 상태 ──────────────────────────────────────────────────────
        self.color_frame: Optional[np.ndarray] = None
        self.depth_frame: Optional[np.ndarray] = None
        self.intrinsics:  Optional[Dict[str, float]] = None
        self.yolo_model  = None   # OBB 모델 (너트+볼트+공구)
        self.pose_model  = None   # Pose 모델 (공구 방향 확정)
        self.bridge      = None

        # ── 로봇 API (백그라운드에서 연결 대기) ──────────────────────────────
        self.dsr_api  = None
        self.gripper  = None

        # ── 작업 큐 ──────────────────────────────────────────────────────────
        self.pending_objects: List[Dict[str, Any]] = []
        self.task_running = False

        # ── ROS pub/sub + 카메라 + YOLO (즉시 시작) ──────────────────────────
        self.status_pub = self.create_publisher(String, "/robot/status", 10)
        self._setup_camera()
        self._setup_yolo()

        self.get_logger().info(
            f"duck_practice_node 준비 완료 | DRY_RUN={DRY_RUN} "
            f"bins={list(BIN_POSITIONS.keys())} ORIGIN_POS={ORIGIN_POS}"
        )

        # 로봇 연결은 블로킹이므로 별도 스레드에서 대기
        threading.Thread(target=self._init_robot, daemon=True).start()

    def _init_robot(self) -> None:
        self.dsr_api, dsr_err = load_dsr_api(self)
        self.gripper, grip_err = load_gripper()
        if dsr_err:
            self.get_logger().warn(f"DSR API 없음: {dsr_err}")
        else:
            self.get_logger().info("DSR 로봇 연결 완료")
        if grip_err:
            self.get_logger().warn(f"Gripper 없음: {grip_err}")
        else:
            self.get_logger().info("Gripper 연결 완료")

    # ── 카메라 구독 세팅 ──────────────────────────────────────────────────────

    def _setup_camera(self) -> None:
        try:
            from cv_bridge import CvBridge
            self.bridge = CvBridge()
        except ImportError as exc:
            self.get_logger().error(f"cv_bridge 없음: {exc}")
            return

        self.create_subscription(Image,      COLOR_TOPIC, self._on_color, 10)
        self.create_subscription(Image,      DEPTH_TOPIC, self._on_depth, 10)
        self.create_subscription(CameraInfo, INFO_TOPIC,  self._on_info,  10)

    def _on_color(self, msg: Image) -> None:
        if self.bridge is None: return
        try:
            self.color_frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self._show_frame()  # 프레임 받을 때마다 즉시 표시
        except Exception as exc:
            self.get_logger().warn(f"컬러 변환 실패: {exc}")

    def _on_depth(self, msg: Image) -> None:
        if self.bridge is None: return
        try:
            self.depth_frame = self.bridge.imgmsg_to_cv2(msg, "passthrough")
        except Exception as exc:
            self.get_logger().warn(f"뎁스 변환 실패: {exc}")

    def _on_info(self, msg: CameraInfo) -> None:
        self.intrinsics = {
            "fx": msg.k[0], "fy": msg.k[4],
            "ppx": msg.k[2], "ppy": msg.k[5],
        }

    # ── YOLO 세팅 ─────────────────────────────────────────────────────────────

    def _setup_yolo(self) -> None:
        if not os.path.exists(YOLO_MODEL_PATH):
            self.get_logger().warn(f"YOLO 모델 없음: {YOLO_MODEL_PATH}")
            return
        try:
            from ultralytics import YOLO
            self.yolo_model = YOLO(YOLO_MODEL_PATH)
            period = 1.0 / max(YOLO_FPS, 0.1)
            self.create_timer(period, self._run_detection)
            self.get_logger().info(f"OBB 모델 로드 완료: {YOLO_MODEL_PATH}")
        except Exception as exc:
            self.get_logger().warn(f"OBB 모델 로드 실패: {exc}")

        # ── Pose 모델 (공구 방향) ──────────────────────────────────────────────
        if not os.path.exists(POSE_MODEL_PATH):
            self.get_logger().warn(f"Pose 모델 없음: {POSE_MODEL_PATH}")
            return
        try:
            from ultralytics import YOLO as _YOLO
            self.pose_model = _YOLO(POSE_MODEL_PATH)
            self.get_logger().info(f"Pose 모델 로드 완료: {POSE_MODEL_PATH}")
        except Exception as exc:
            self.get_logger().warn(f"Pose 모델 로드 실패: {exc}")

    # ── 뎁스 → 3D 변환 ───────────────────────────────────────────────────────

    def _depth_at(self, cx: int, cy: int) -> Optional[float]:
        if self.depth_frame is None:
            return None
        h, w = self.depth_frame.shape[:2]
        for r in (2, 5, 10, 20):
            patch = self.depth_frame[
                max(0, cy-r):min(h, cy+r+1),
                max(0, cx-r):min(w, cx+r+1),
            ]
            valid = patch[patch > 0]
            if len(valid) >= 5:
                return float(np.median(valid))
        return None

    def _pixel_to_3d(self, cx: int, cy: int, z_mm: float) -> Optional[Dict[str, float]]:
        if self.intrinsics is None:
            return None
        fx, fy = self.intrinsics["fx"], self.intrinsics["fy"]
        ppx, ppy = self.intrinsics["ppx"], self.intrinsics["ppy"]
        return {
            "x": round((cx - ppx) * z_mm / fx, 1),
            "y": round((cy - ppy) * z_mm / fy, 1),
            "z": round(z_mm, 1),
        }

    # ── YOLO 추론 타이머 ──────────────────────────────────────────────────────

    def _run_pose_full_image(self, image: np.ndarray) -> List[Dict[str, Any]]:
        """전체 이미지에서 pose 모델 실행 → 공구별 bbox + yaw 리스트 반환."""
        if self.pose_model is None:
            return []
        try:
            results = self.pose_model(image, verbose=False)
        except Exception as exc:
            self.get_logger().warn(f"pose 추론 실패: {exc}")
            return []

        pose_tools = []
        for result in results:
            for pd in extract_pose_detections(result):
                kps = pd.get("keypoints")
                yaw = pose_grasp_yaw(kps) if kps is not None else None
                pose_tools.append({
                    "x1": pd["x1"], "y1": pd["y1"],
                    "x2": pd["x2"], "y2": pd["y2"],
                    "confidence": pd["confidence"],
                    "yaw": yaw,
                })
        return pose_tools

    def _run_detection(self) -> None:
        if self.yolo_model is None or self.color_frame is None or self.task_running:
            return
        image = self.color_frame.copy()

        # ① OBB 모델: 너트·볼트·공구 전체 감지
        try:
            obb_results = self.yolo_model(image, verbose=False)
        except Exception as exc:
            self.get_logger().warn(f"OBB 추론 실패: {exc}")
            return

        detections: List[Dict[str, Any]] = []
        for result in obb_results:
            detections.extend(extract_detections(result))

        # ② 전체 이미지에서 pose 모델 실행 (공구 방향 확정)
        pose_tools = self._run_pose_full_image(image)
        used_pose: set = set()

        def _iou(det, pt):
            ax1,ay1,ax2,ay2 = det["x1"],det["y1"],det["x2"],det["y2"]
            bx1,by1,bx2,by2 = pt["x1"],pt["y1"],pt["x2"],pt["y2"]
            ix1,iy1 = max(ax1,bx1), max(ay1,by1)
            ix2,iy2 = min(ax2,bx2), min(ay2,by2)
            iw,ih = max(0,ix2-ix1), max(0,iy2-iy1)
            inter = iw*ih
            if inter == 0: return 0.0
            ua = (ax2-ax1)*(ay2-ay1)+(bx2-bx1)*(by2-by1)-inter
            return inter/ua if ua>0 else 0.0

        new_objects: List[Dict[str, Any]] = []
        counts: Dict[str, int] = {}
        for det in detections:
            parsed = parse_label(det["class_name"])
            if parsed.get("ignored"):
                continue
            if parsed.get("category") not in TARGET_CATEGORIES:
                continue

            cx = (det["x1"] + det["x2"]) // 2
            cy = (det["y1"] + det["y2"]) // 2
            z_mm = self._depth_at(cx, cy)
            if not z_mm:
                self.get_logger().warn(
                    f"뎁스 없음: {det['class_name']} at ({cx},{cy}) — 스킵"
                )
                continue
            coords = self._pixel_to_3d(cx, cy, z_mm)
            if coords is None:
                continue

            cls = det["class_name"]
            counts[cls] = counts.get(cls, 0) + 1
            category = parsed.get("category")

            # ③ yaw 결정
            if category == "tool":
                # 전체 이미지 pose 결과와 IoU 매칭
                best_iou, best_idx, yaw = 0.0, -1, None
                for pi, pt in enumerate(pose_tools):
                    if pi in used_pose:
                        continue
                    iou = _iou(det, pt)
                    if iou > best_iou:
                        best_iou, best_idx = iou, pi
                if best_idx >= 0 and best_iou > 0.1:
                    used_pose.add(best_idx)
                    yaw = pose_tools[best_idx]["yaw"]
                if yaw is None:
                    self.get_logger().warn(f"{cls}: pose 실패 → 스킵")
                    continue
                self.get_logger().info(f"{cls}: pose yaw={yaw}°")
            else:
                yaw = obb_grasp_yaw(det.get("obb_angle_deg"), category)

            obj: Dict[str, Any] = {
                "id": f"{category}_{parsed.get('color') or 'x'}_{counts[cls]:03d}",
                "class_name":  cls,
                "category":   category,
                "color":      parsed.get("color"),
                "shape":      parsed.get("shape"),
                "name":       parsed.get("name") or cls,
                "confidence": round(det["confidence"], 4),
                "depth_mm":   z_mm,
                "camera_coordinates": coords,
                "camera_unit": "mm",
            }
            if yaw is not None:
                obj["grasp_yaw_offset_deg"] = yaw
            new_objects.append(obj)

        if new_objects:
            self.pending_objects = new_objects
            self.get_logger().info(
                f"감지: {len(new_objects)}개 "
                f"({[o['id'] for o in new_objects]})"
            )

        self._last_detections = detections

    def _show_frame(self) -> None:
        if self.color_frame is None:
            return
        display = self.color_frame.copy()

        # 최근 detection 결과 overlay
        for det in getattr(self, "_last_detections", []):
            parsed = parse_label(det["class_name"])
            if parsed.get("ignored"):
                continue
            x1, y1, x2, y2 = det["x1"], det["y1"], det["x2"], det["y2"]
            category = parsed.get("category")
            if category == "tool":
                color = (255, 128, 0)
            elif category == "bolt":
                color = (0, 200, 255)
            elif category == "nut":
                color = (0, 255, 80)
            else:
                color = (160, 160, 160)

            cv2.rectangle(display, (x1, y1), (x2, y2), color, 2)
            label = f"{det['class_name']} {det['confidence']*100:.0f}%"
            cv2.putText(display, label, (x1, y1 - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
            cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
            cv2.circle(display, (cx, cy), 4, (0, 0, 255), -1)

        state = "작업 중" if self.task_running else "대기 중"
        cv2.putText(display, f"[{state}] 감지: {len(self.pending_objects)}개",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        cv2.imshow("Duck Practice", display)
        cv2.waitKey(1)

    # ── 로봇 동작 헬퍼 ───────────────────────────────────────────────────────

    def _get_pose(self) -> List[float]:
        if not self.dsr_api:
            raise RuntimeError("DSR API 없음")
        return list(self.dsr_api["get_current_posx"]()[0])

    def _movel(self, pose: List[float], relative: bool = False,
               vel: float = VELOCITY, acc: float = ACCEL) -> None:
        if not self.dsr_api:
            raise RuntimeError("DSR API 없음")
        posx = self.dsr_api["posx"]
        if relative:
            self.dsr_api["movel"](
                posx(pose), vel=vel, acc=acc, mod=self.dsr_api["DR_MV_MOD_REL"]
            )
        else:
            self.dsr_api["movel"](posx(pose), vel=vel, acc=acc)
        self.dsr_api["mwait"]()

    def _close_gripper(self) -> None:
        if not self.gripper:
            raise RuntimeError("Gripper 없음")
        self.gripper.close_gripper()
        time.sleep(0.8)

    def _open_gripper(self) -> None:
        if not self.gripper:
            raise RuntimeError("Gripper 없음")
        self.gripper.open_gripper()
        time.sleep(0.8)

    def _publish_status(self, **payload) -> None:
        msg = String()
        msg.data = json.dumps({
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            **payload,
        }, ensure_ascii=False)
        self.status_pub.publish(msg)

    # ── pick-and-place 한 사이클 ──────────────────────────────────────────────

    def _pick_and_place(self, obj: Dict[str, Any], index: int, total: int) -> None:
        obj_id   = obj["id"]
        category = obj.get("category", "object")

        # ── 물건 라벨 → 드롭 위치 조회 ───────────────────────────────────────
        item_label = build_item_label(obj)
        drop_pose  = BIN_POSITIONS.get(item_label) if item_label else None
        if drop_pose is None:
            raise ValueError(
                f"{obj_id}: 드롭 위치 없음 (label={item_label!r}). "
                f"category={obj.get('category')} color={obj.get('color')} "
                f"shape={obj.get('shape')} name={obj.get('name')}"
            )

        # ── 카메라 → 로봇 베이스 좌표 변환 ───────────────────────────────────
        robot_pose = self._get_pose()
        base = camera_to_base(
            obj["camera_coordinates"],
            robot_pose,
            GRIPPER_TO_CAMERA_PATH,
            obj.get("camera_unit", "mm"),
        )

        yaw_offset = float(obj.get("grasp_yaw_offset_deg") or 0.0)
        pick_rz    = ORIGIN_POS[5] + yaw_offset
        pick_pose  = [
            base["x"], base["y"], base["z"],
            ORIGIN_POS[3], ORIGIN_POS[4], pick_rz,
        ]
        drop_high = drop_pose[:2] + [drop_pose[2] + DROP_HIGH_MM] + drop_pose[3:]

        self.get_logger().info(
            f"[{index}/{total}] {obj_id} (label={item_label}) | "
            f"픽 {pick_pose} | 드롭 {drop_pose}"
        )
        self._publish_status(
            state="sort_item_ready",
            current_target_id=obj_id,
            message=f"{item_label} 픽-플레이스 준비",
            task_progress={"current": index - 1, "total": total},
        )

        if DRY_RUN:
            self.get_logger().info(f"DRY_RUN: {obj_id} 이동 생략")
            return

        # ① 픽업 위치 이동
        self._publish_status(state="moving", current_target_id=obj_id,
                             message=f"{item_label} 픽업 위치로 이동",
                             task_progress={"current": index - 1, "total": total})
        self._movel(pick_pose)

        # ② 하강 + 그리퍼 닫기
        self._publish_status(state="picking", current_target_id=obj_id,
                             message=f"{item_label} 집는 중",
                             task_progress={"current": index - 1, "total": total})
        self._movel([0, 0, DESCEND_MM, 0, 0, 0], relative=True,
                    vel=PICK_VEL, acc=PICK_ACC)
        self._close_gripper()

        # ③ 리프트
        self._movel([0, 0, LIFT_MM, 0, 0, 0], relative=True,
                    vel=PICK_VEL, acc=PICK_ACC)

        # ④ 드롭 위치 이동
        self._publish_status(state="moving", current_target_id=obj_id,
                             message=f"{item_label} 드롭 위치로 이동",
                             task_progress={"current": index - 1, "total": total})
        self._movel(drop_high)
        self._movel(drop_pose)

        # ⑤ 그리퍼 열기
        self._publish_status(state="placing", current_target_id=obj_id,
                             message=f"{item_label} 슬롯에 내려놓는 중",
                             task_progress={"current": index - 1, "total": total})
        self._open_gripper()

        # ⑥ 리프트 (드롭 후)
        self._movel(drop_high)

        self._publish_status(state="sort_item_done", current_target_id=obj_id,
                             message=f"{item_label} 완료",
                             task_progress={"current": index, "total": total})

    # ── 감지 결과 전체 처리 ───────────────────────────────────────────────────

    @staticmethod
    def _class_sort_key(obj: Dict[str, Any]) -> int:
        """클래스 번호순 정렬 키. '01_B_C_N' → 1, 'Hammer' → 99."""
        cls = obj.get("class_name", "")
        head = cls.split("_")[0]
        return int(head) if head.isdigit() else 99

    def process_pending(self) -> None:
        if self.task_running or not self.pending_objects:
            return

        objects = sorted(self.pending_objects, key=self._class_sort_key)
        self.pending_objects = []
        self.task_running = True
        total = len(objects)

        self.get_logger().info(f"작업 시작: 대상 {total}개")
        self._publish_status(state="sorting", current_target_id=None,
                             message=f"정리 작업 시작: {total}개",
                             task_progress={"current": 0, "total": total})

        if not DRY_RUN:
            self._movel(ORIGIN_POS)
            self._open_gripper()

        for idx, obj in enumerate(objects, start=1):
            try:
                self._pick_and_place(obj, idx, total)
            except Exception as exc:
                self.get_logger().error(f"{obj['id']} 실패: {exc}")
                self._publish_status(state="error", current_target_id=obj["id"],
                                     message=str(exc),
                                     task_progress={"current": idx, "total": total})

        if not DRY_RUN:
            self._movel(ORIGIN_POS)

        self._publish_status(state="idle", current_target_id=None,
                             message="정리 작업 완료",
                             task_progress={"current": total, "total": total})
        self.get_logger().info("모든 작업 완료. 다음 감지 대기 중...")
        self.task_running = False


# ─────────────────────────────────────────────────────────────────────────────
# 엔트리 포인트
# ─────────────────────────────────────────────────────────────────────────────

def main(args=None) -> None:
    rclpy.init(args=args)
    node = DuckPracticeNode()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            node.process_pending()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
