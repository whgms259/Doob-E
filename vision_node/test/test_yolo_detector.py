"""Unit tests for vision_node.yolo_detector — using fake Result objects."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE_ROOT))

from vision_node.yolo_detector import (   # noqa: E402
    extract_yolo_detections,
    tensor_array,
    tensor_scalar,
)


# ---------------------------------------------------------------------------
# Fakes — mimic the ultralytics Result API surface our code touches
# ---------------------------------------------------------------------------

class FakeBox:
    def __init__(self, cls_idx, conf, xyxy):
        self.cls = np.array([cls_idx])
        self.conf = np.array([conf])
        self.xyxy = np.array([xyxy])


class FakeOBB:
    def __init__(self, cls_idx, conf, points=None, xywhr=None):
        self.cls = np.array([cls_idx])
        self.conf = np.array([conf])
        if points is not None:
            self.xyxyxyxy = np.array([np.array(points).flatten()])
            mins = np.array(points).min(axis=0)
            maxs = np.array(points).max(axis=0)
            self.xyxy = np.array([[mins[0], mins[1], maxs[0], maxs[1]]])
        if xywhr is not None:
            self.xywhr = np.array([xywhr])


class FakeResult:
    def __init__(self, names, boxes=None, obb=None):
        self.names = names
        self.boxes = boxes
        self.obb = obb


# ---------------------------------------------------------------------------
# Tensor unwrap helpers
# ---------------------------------------------------------------------------

class TestTensorScalar:
    def test_numpy_scalar(self):
        assert tensor_scalar(np.float32(3.14)) == pytest.approx(3.14, rel=1e-5)

    def test_plain_int(self):
        assert tensor_scalar(42) == 42


class TestTensorArray:
    def test_numpy_passthrough(self):
        arr = np.array([1.0, 2.0, 3.0])
        out = tensor_array(arr)
        np.testing.assert_array_equal(out, arr)


# ---------------------------------------------------------------------------
# Extraction
# ---------------------------------------------------------------------------

class TestExtractAxisAlignedBoxes:
    def test_single_bbox(self):
        result = FakeResult(
            names={0: "R_H_N"},
            boxes=[FakeBox(cls_idx=0, conf=0.95, xyxy=[100, 200, 150, 250])],
        )
        out = extract_yolo_detections(result)
        assert len(out) == 1
        d = out[0]
        assert d["class_name"] == "R_H_N"
        assert d["x1"] == 100 and d["y1"] == 200
        assert d["x2"] == 150 and d["y2"] == 250
        assert d["confidence"] == pytest.approx(0.95, rel=1e-3)
        assert d["bbox_mode"] == "xyxy"

    def test_multiple_bboxes(self):
        result = FakeResult(
            names={0: "R_H_N", 1: "B_T_N"},
            boxes=[
                FakeBox(0, 0.9, [10, 10, 20, 20]),
                FakeBox(1, 0.7, [30, 30, 40, 40]),
            ],
        )
        out = extract_yolo_detections(result)
        assert len(out) == 2
        assert out[0]["class_name"] == "R_H_N"
        assert out[1]["class_name"] == "B_T_N"

    def test_no_boxes_returns_empty(self):
        result = FakeResult(names={}, boxes=None)
        assert extract_yolo_detections(result) == []


class TestExtractObbBoxes:
    def test_obb_with_points(self):
        # Square rotated 0° at (50, 50), 20×20
        points = [[40, 40], [60, 40], [60, 60], [40, 60]]
        result = FakeResult(
            names={0: "HAMMER"},
            obb=[FakeOBB(cls_idx=0, conf=0.85, points=points, xywhr=[50, 50, 20, 20, 0.0])],
        )
        out = extract_yolo_detections(result)
        assert len(out) == 1
        d = out[0]
        assert d["class_name"] == "HAMMER"
        assert d["bbox_mode"] == "obb"
        assert d["x1"] == 40 and d["y1"] == 40
        assert d["x2"] == 60 and d["y2"] == 60
        assert d["obb_w"] == pytest.approx(20.0)
        assert d["obb_h"] == pytest.approx(20.0)
        assert d["obb_angle_deg"] == pytest.approx(0.0)
        assert len(d["obb_points"]) == 4

    def test_obb_radian_to_degree_conversion(self):
        # ultralytics returns rotation in radians; we expect degrees out
        radian = math.pi / 4   # 45°
        result = FakeResult(
            names={0: "DRIVER"},
            obb=[FakeOBB(cls_idx=0, conf=0.5,
                         points=[[0, 0], [1, 0], [1, 1], [0, 1]],
                         xywhr=[0.5, 0.5, 1, 1, radian])],
        )
        out = extract_yolo_detections(result)
        assert out[0]["obb_angle_deg"] == pytest.approx(45.0, rel=1e-4)


class TestMixedBboxAndObb:
    def test_both_lists_combined(self):
        result = FakeResult(
            names={0: "R_H_N", 1: "HAMMER"},
            boxes=[FakeBox(0, 0.9, [10, 10, 20, 20])],
            obb=[FakeOBB(1, 0.8,
                         points=[[100, 100], [120, 100], [120, 120], [100, 120]],
                         xywhr=[110, 110, 20, 20, 0.0])],
        )
        out = extract_yolo_detections(result)
        assert len(out) == 2
        # axis-aligned first, then OBB
        assert out[0]["bbox_mode"] == "xyxy"
        assert out[1]["bbox_mode"] == "obb"
