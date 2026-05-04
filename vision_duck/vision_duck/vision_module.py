"""vision_module.py — Module 1: YOLO 기반 객체 감지

Interface 1 (Vision Data) 형식 dict 출력:
    {
      "topic": "/vision/detected_objects",
      "timestamp": "2026-05-04T15:00:00Z",
      "total_count": N,
      "objects": [
        {"id": "obj_001", "category": "nut", "color": "red", "shape": "triangle",
         "coordinates": {"x": ..., "y": ..., "z": ...}},
        ...
      ]
    }

yolo_pract5.py의 CV 부분 (모델 추론 + 픽셀→로봇 좌표 변환)을 추출·모듈화.
모터 동작 일체 없음.

────────────────────────────────────────────────────────────────────
사용법 (사전 조건: M0609 bringup + RealSense bringup + ROS2/DSR 소싱)

  # 1) 단발 감지 후 JSON 1회 출력 (Module 2 등 외부에서 호출하는 기본 모드)
  python3 vision_module.py

  # 2) 라이브 모니터링 — OpenCV 창에 카메라 + YOLO 박스 실시간 표시
  #    'q' 키로 종료. 초록 박스 = 출력 대상(nut), 회색 박스 = 비대상(HAND 등)
  python3 vision_module.py monitor
────────────────────────────────────────────────────────────────────
"""

import os
import sys
import glob
from datetime import datetime, timezone

import cv2
import numpy as np
import rclpy
from scipy.spatial.transform import Rotation
from ultralytics import YOLO

# ── Calibration_Tutorial 폴더의 realsense.py 사용 (sys.path 자동 추가) ─────
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_CALIB_DIR = os.path.join(_THIS_DIR, "Calibration_Tutorial")
if _CALIB_DIR not in sys.path:
    sys.path.insert(0, _CALIB_DIR)

from realsense import ImgNode  # noqa: E402

import DR_init  # noqa: E402
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"
# DR_init의 더블언더스코어 속성은 클래스 안에서 직접 접근 시 name mangling이 발생함
# (DR_init.__dsr__id → DR_init._ClassName__dsr__id) → setattr로 우회
setattr(DR_init, "__dsr__id", ROBOT_ID)
setattr(DR_init, "__dsr__model", ROBOT_MODEL)

# ── 라벨 매핑 ──────────────────────────────────────────────────────────────
# 모델 클래스 라벨 포맷: <COLOR>_<SHAPE>_<TYPE> 예: "R_T_N", "B_H_N"
# HAND 등 비표준 라벨은 출력 제외
_COLOR_MAP = {"R": "red", "B": "blue", "G": "green", "Y": "yellow"}
_SHAPE_MAP = {"T": "triangle", "R": "square", "H": "hexagon", "C": "cross"}  # R = Rectangle = square
_TYPE_MAP  = {"N": "nut"}  # 모델 확장 시 "B": "bolt" 추가

# ── 경로 ──────────────────────────────────────────────────────────────────
_CALIB_NPY = os.path.join(_CALIB_DIR, "T_gripper2camera.npy")


def _latest_model_path() -> str:
    candidates = sorted(glob.glob(os.path.join(_THIS_DIR, "dobby5", "train_*", "weights", "best.pt")))
    if not candidates:
        raise FileNotFoundError("dobby5/train_*/weights/best.pt 모델 가중치 없음")
    return candidates[-1]


def _parse_label(label: str):
    """모델 클래스 라벨 → (category, color, shape).
    HAND 같은 비표준 라벨은 (None, None, None) 반환 → 출력에서 제외.
    """
    if not label or label == "HAND":
        return None, None, None
    parts = label.split("_")
    if len(parts) != 3:
        return None, None, None
    c, s, t = parts
    return _TYPE_MAP.get(t), _COLOR_MAP.get(c), _SHAPE_MAP.get(s)


def _now_iso() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


class VisionDetector:
    """RealSense + YOLO 단발 감지 모듈."""

    def __init__(self, model_path: str = None, conf_threshold: float = 0.5):
        self.conf_threshold = conf_threshold
        self.model = YOLO(model_path or _latest_model_path())

        if not rclpy.ok():
            rclpy.init()

        # DSR 노드 (현재 그리퍼 자세 조회 → 카메라 좌표 변환)
        self._dsr_node = rclpy.create_node("vision_module_dsr", namespace=ROBOT_ID)
        setattr(DR_init, "__dsr__node", self._dsr_node)
        from DSR_ROBOT2 import get_current_posx  # noqa: E402  - 노드 주입 후에 import
        self._get_current_posx = get_current_posx

        # RealSense 카메라 노드
        self.img_node = ImgNode()
        self.gripper2cam = np.load(_CALIB_NPY)

        print("카메라 intrinsics 수신 대기...")
        while self.img_node.get_camera_intrinsic() is None:
            rclpy.spin_once(self.img_node, timeout_sec=0.5)
        print("카메라 intrinsics 수신 완료")

    def _pose_matrix(self, x, y, z, rx, ry, rz):
        R = Rotation.from_euler("ZYZ", [rx, ry, rz], degrees=True).as_matrix()
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = [x, y, z]
        return T

    def _pixel_to_robot(self, cx, cy, depth_frame, intrinsics):
        z = float(depth_frame[cy, cx])
        if z == 0:
            return None
        cam_x = (cx - intrinsics["ppx"]) * z / intrinsics["fx"]
        cam_y = (cy - intrinsics["ppy"]) * z / intrinsics["fy"]
        coord = np.array([cam_x, cam_y, z, 1.0])
        base2gripper = self._pose_matrix(*self._get_current_posx()[0])
        base2cam = base2gripper @ self.gripper2cam
        robot_coord = base2cam @ coord
        return robot_coord[:3]

    def detect_once(self) -> dict:
        """1회 캡처 → 추론 → Interface 1 형식 dict 반환."""
        color = depth = None
        for _ in range(20):
            rclpy.spin_once(self.img_node, timeout_sec=0.1)
            color = self.img_node.get_color_frame()
            depth = self.img_node.get_depth_frame()
            if color is not None and depth is not None:
                break

        if color is None or depth is None:
            return {"topic": "/vision/detected_objects", "timestamp": _now_iso(),
                    "total_count": 0, "objects": []}

        intrinsics = self.img_node.get_camera_intrinsic()
        results = self.model.predict(source=color, conf=self.conf_threshold, verbose=False)
        boxes = results[0].boxes

        objects = []
        for box in boxes:
            label = self.model.names[int(box.cls[0])]
            category, color_name, shape = _parse_label(label)
            if category is None:
                continue

            x1, y1, x2, y2 = map(int, box.xyxy[0])
            cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
            robot_pos = self._pixel_to_robot(cx, cy, depth, intrinsics)
            if robot_pos is None:
                continue

            objects.append({
                "id": f"obj_{len(objects)+1:03d}",
                "category": category,
                "color": color_name,
                "shape": shape,
                "coordinates": {
                    "x": float(robot_pos[0]),
                    "y": float(robot_pos[1]),
                    "z": float(robot_pos[2]),
                },
            })

        return {
            "topic": "/vision/detected_objects",
            "timestamp": _now_iso(),
            "total_count": len(objects),
            "objects": objects,
        }

    def monitor(self, conf_threshold: float = None):
        """라이브 모니터링: 카메라 프레임 + YOLO 박스를 OpenCV 창에 실시간 표시.
        'q' 키로 종료. 출력 대상(nut)은 초록 박스, 비대상(HAND 등)은 회색 박스로 구분.
        """
        if conf_threshold is None:
            conf_threshold = self.conf_threshold
        print("📹 모니터링 시작 — 'q' 키로 종료")

        while True:
            rclpy.spin_once(self.img_node, timeout_sec=0.1)
            color = self.img_node.get_color_frame()
            if color is None:
                continue

            results = self.model.predict(source=color, conf=conf_threshold, verbose=False)
            boxes = results[0].boxes

            display = color.copy()
            valid = 0
            for box in boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                label = self.model.names[int(box.cls[0])]
                conf  = float(box.conf[0])

                category, _, _ = _parse_label(label)
                box_color = (0, 255, 0) if category else (160, 160, 160)
                if category:
                    valid += 1

                cv2.rectangle(display, (x1, y1), (x2, y2), box_color, 2)
                cv2.putText(display, f"{label} {conf*100:.1f}%",
                            (x1, max(y1 - 8, 14)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, box_color, 1)

            cv2.putText(display,
                        f"valid: {valid} / total: {len(boxes)}  conf>={conf_threshold:.2f}  (q to quit)",
                        (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.imshow("YOLO Vision Monitor", display)

            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

        cv2.destroyAllWindows()

    def shutdown(self):
        try:
            self.img_node.destroy_node()
        except Exception:
            pass
        try:
            self._dsr_node.destroy_node()
        except Exception:
            pass


if __name__ == "__main__":
    import json
    import sys

    detector = VisionDetector()
    try:
        if len(sys.argv) > 1 and sys.argv[1] == "monitor":
            detector.monitor()
        else:
            payload = detector.detect_once()
            print(json.dumps(payload, indent=2, ensure_ascii=False))
    finally:
        detector.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
