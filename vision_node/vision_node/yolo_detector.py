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
