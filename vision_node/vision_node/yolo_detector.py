"""YOLO output extraction helpers — verbatim from ``robot_web/server.py:1759-1821``.

Pure given a YOLO Result object: takes the model output, returns a list of
``{class_name, x1, y1, x2, y2, confidence, bbox_mode, obb_*}`` dicts.

Two modes coexist:
  - regular bbox (``result.boxes``) — axis-aligned ``xyxy``
  - OBB (``result.obb``) — oriented, with ``xywhr`` (cx, cy, w, h, rotation)
    plus 4 corner points ``xyxyxyxy``

The function tolerates either being absent. No ROS / numpy / torch
dependency at import time — torch tensors are detected via duck-typing.
"""
from __future__ import annotations

import math
from typing import Any, Dict, List


def tensor_scalar(value: Any) -> Any:
    """Unwrap a 0-d tensor / numpy scalar into a Python number."""
    if hasattr(value, "item"):
        return value.item()
    return value


def tensor_array(value: Any) -> Any:
    """Move a torch tensor to CPU numpy if needed; otherwise pass through."""
    if hasattr(value, "detach"):
        value = value.detach().cpu().numpy()
    return value


def _cls_index(box: Any) -> int:
    cls = box.cls
    if hasattr(cls, "__len__"):
        cls = cls[0]
    return int(tensor_scalar(cls))


def _conf(box: Any) -> float:
    conf = box.conf
    if hasattr(conf, "__len__"):
        conf = conf[0]
    return float(tensor_scalar(conf))


def _extract_bbox_detections(result: Any) -> List[Dict[str, Any]]:
    """Axis-aligned bbox extraction (``result.boxes``)."""
    detections: List[Dict[str, Any]] = []
    boxes = getattr(result, "boxes", None)
    if boxes is None:
        return detections
    for box in boxes:
        x1, y1, x2, y2 = (int(v) for v in tensor_array(box.xyxy[0]))
        detections.append({
            "class_name": result.names[_cls_index(box)],
            "x1": x1,
            "y1": y1,
            "x2": x2,
            "y2": y2,
            "confidence": _conf(box),
            "bbox_mode": "xyxy",
        })
    return detections


def _extract_obb_detections(result: Any) -> List[Dict[str, Any]]:
    """Oriented-bbox extraction (``result.obb``)."""
    detections: List[Dict[str, Any]] = []
    obb = getattr(result, "obb", None)
    if obb is None:
        return detections
    for box in obb:
        points = None
        if hasattr(box, "xyxyxyxy"):
            points = tensor_array(box.xyxyxyxy[0]).reshape(-1, 2)

        angle_deg = None
        obb_w = None
        obb_h = None
        if hasattr(box, "xywhr"):
            try:
                xywhr = tensor_array(box.xywhr[0])
                obb_w = float(xywhr[2])
                obb_h = float(xywhr[3])
                angle_deg = math.degrees(float(xywhr[4]))
            except Exception:                          # noqa: BLE001
                angle_deg = None

        if points is not None:
            x1, y1 = points.min(axis=0)
            x2, y2 = points.max(axis=0)
            obb_points = [
                {"x": round(float(x), 1), "y": round(float(y), 1)}
                for x, y in points
            ]
        else:
            x1, y1, x2, y2 = (float(v) for v in tensor_array(box.xyxy[0]))
            obb_points = None

        detections.append({
            "class_name": result.names[_cls_index(box)],
            "x1": int(x1),
            "y1": int(y1),
            "x2": int(x2),
            "y2": int(y2),
            "confidence": _conf(box),
            "bbox_mode": "obb",
            "obb_points": obb_points,
            "obb_angle_deg": angle_deg,
            "obb_w": obb_w,
            "obb_h": obb_h,
        })
    return detections


def extract_yolo_detections(result: Any) -> List[Dict[str, Any]]:
    """Combine axis-aligned and OBB detections from one YOLO Result."""
    return _extract_bbox_detections(result) + _extract_obb_detections(result)


def bbox_containment(small: Dict[str, Any], large: Dict[str, Any]) -> float:
    """작은 박스(small)가 큰 박스(large)에 얼마나 포함되는지 [0, 1].

    intersection / small_area. IoU와 달리 *비대칭* — phantom duplicate 검출용.
    예) 멍키 전체 박스 안에 헤드만 잡은 박스가 100% 들어가면 1.0 → 헤드 박스 drop 후보.
    """
    sx1, sy1, sx2, sy2 = small["x1"], small["y1"], small["x2"], small["y2"]
    lx1, ly1, lx2, ly2 = large["x1"], large["y1"], large["x2"], large["y2"]
    iw = max(0, min(sx2, lx2) - max(sx1, lx1))
    ih = max(0, min(sy2, ly2) - max(sy1, ly1))
    inter = iw * ih
    s_area = max(0, sx2 - sx1) * max(0, sy2 - sy1)
    return float(inter) / float(s_area) if s_area > 0 else 0.0


def bbox_iou(d1: Dict[str, Any], d2: Dict[str, Any]) -> float:
    """Axis-aligned IoU between two detections.

    Both inputs must have ``x1``/``y1``/``x2``/``y2`` keys (as produced by
    ``extract_yolo_detections`` and ``extract_pose_detections``). For OBB
    detections, x1..y2 are the min/max of the rotated 4 points — that is
    the axis-aligned envelope, sufficient for "is this the same object?"
    matching since both models see the same physical tool.
    """
    ax1, ay1, ax2, ay2 = d1["x1"], d1["y1"], d1["x2"], d1["y2"]
    bx1, by1, bx2, by2 = d2["x1"], d2["y1"], d2["x2"], d2["y2"]
    iw = max(0, min(ax2, bx2) - max(ax1, bx1))
    ih = max(0, min(ay2, by2) - max(ay1, by1))
    inter = iw * ih
    a_area = max(0, ax2 - ax1) * max(0, ay2 - ay1)
    b_area = max(0, bx2 - bx1) * max(0, by2 - by1)
    union = a_area + b_area - inter
    return float(inter) / float(union) if union > 0 else 0.0


def extract_pose_detections(result: Any) -> List[Dict[str, Any]]:
    """Pose (keypoint) extraction. Returns one detection per box in
    ``result.boxes`` with an additional ``keypoints`` list shaped::

        [{"x": float_px, "y": float_px, "v": float}, ...]

    ``v`` is the per-keypoint confidence from the model — distinct from
    the dataset visibility flag (where ``0`` meant "not labeled"). For
    consumers, treat ``v <= visibility_threshold`` as missing.
    """
    detections: List[Dict[str, Any]] = []
    boxes = getattr(result, "boxes", None)
    keypoints_obj = getattr(result, "keypoints", None)
    if boxes is None or keypoints_obj is None:
        return detections

    kp_xy = tensor_array(keypoints_obj.xy) if hasattr(keypoints_obj, "xy") else None
    kp_conf = tensor_array(keypoints_obj.conf) if hasattr(keypoints_obj, "conf") else None
    if kp_xy is None or len(kp_xy) == 0:
        return detections

    for i, box in enumerate(boxes):
        x1, y1, x2, y2 = (int(v) for v in tensor_array(box.xyxy[0]))
        kpts: List[Dict[str, Any]] = []
        if i < len(kp_xy):
            for j, (kx, ky) in enumerate(kp_xy[i]):
                kv = float(kp_conf[i][j]) if (kp_conf is not None and i < len(kp_conf)) else 1.0
                kpts.append({"x": float(kx), "y": float(ky), "v": kv})
        detections.append({
            "class_name": result.names[_cls_index(box)],
            "x1": x1,
            "y1": y1,
            "x2": x2,
            "y2": y2,
            "confidence": _conf(box),
            "bbox_mode": "xyxy_pose",
            "keypoints": kpts,
        })
    return detections
