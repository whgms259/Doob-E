"""Unit tests for target_selector_node.vision_history."""
import sys
import time
from pathlib import Path

import pytest

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
COMMON_ROOT = PACKAGE_ROOT.parent / "common"
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(COMMON_ROOT))

from target_selector_node.vision_history import (   # noqa: E402
    VisionHistory,
    apply_median_position,
    make_stable_sort_vision,
    median,
    object_confidence,
    stable_object_key,
)


# ---------------------------------------------------------------------------
# Pure helpers
# ---------------------------------------------------------------------------

class TestStableObjectKey:
    def test_same_bucket_same_key(self):
        a = {"category": "bolt", "color": "red", "shape": "hexagon",
             "name": "red hexagon bolt", "bbox": {"cx": 100, "cy": 200}}
        b = {"category": "bolt", "color": "red", "shape": "hexagon",
             "name": "red hexagon bolt", "bbox": {"cx": 110, "cy": 195}}
        # Same 80px bucket
        assert stable_object_key(a) == stable_object_key(b)

    def test_different_color_different_key(self):
        a = {"category": "bolt", "color": "red", "bbox": {"cx": 100, "cy": 200}}
        b = {"category": "bolt", "color": "blue", "bbox": {"cx": 100, "cy": 200}}
        assert stable_object_key(a) != stable_object_key(b)

    def test_pixel_field_fallback(self):
        # Object with no bbox but with pixel
        a = {"category": "bolt", "color": "red", "pixel": {"x": 100, "y": 200}}
        key = stable_object_key(a)
        assert key[4] == 1  # 100 // 80 == 1
        assert key[5] == 2  # 200 // 80 == 2


class TestObjectConfidence:
    def test_float_value(self):
        assert object_confidence({"confidence": 0.85}) == 0.85

    def test_missing(self):
        assert object_confidence({}) == 0.0

    def test_none(self):
        assert object_confidence({"confidence": None}) == 0.0

    def test_invalid(self):
        assert object_confidence({"confidence": "garbage"}) == 0.0


class TestMedian:
    def test_odd_count(self):
        assert median([1, 2, 3]) == 2

    def test_even_count(self):
        assert median([1, 2, 3, 4]) == 2.5

    def test_skip_none(self):
        assert median([None, 1.0, 2.0]) == 1.5

    def test_skip_invalid(self):
        assert median([None, "garbage", 5, 10]) == 7.5

    def test_empty(self):
        assert median([]) is None


class TestApplyMedianPosition:
    def test_replaces_bbox_centre(self):
        obj = {"bbox": {"cx": 0, "cy": 0}}
        frames = [
            {"bbox": {"cx": 10, "cy": 100}},
            {"bbox": {"cx": 20, "cy": 200}},
            {"bbox": {"cx": 30, "cy": 300}},
        ]
        apply_median_position(obj, frames)
        assert obj["bbox"]["cx"] == 20
        assert obj["bbox"]["cy"] == 200

    def test_replaces_depth(self):
        obj = {"depth_mm": 0.0, "bbox": None}
        frames = [{"depth_mm": 100}, {"depth_mm": 200}, {"depth_mm": 300}]
        apply_median_position(obj, frames)
        assert obj["depth_mm"] == 200

    def test_replaces_coordinates_list(self):
        obj = {"coordinates": [0.0, 0.0, 0.0], "bbox": None}
        frames = [
            {"coordinates": [10, 100, 1000]},
            {"coordinates": [20, 200, 2000]},
            {"coordinates": [30, 300, 3000]},
        ]
        apply_median_position(obj, frames)
        assert obj["coordinates"] == [20, 200, 2000]


# ---------------------------------------------------------------------------
# VisionHistory buffer
# ---------------------------------------------------------------------------

class TestVisionHistory:
    def test_remember_and_recent(self):
        h = VisionHistory(retention_seconds=10.0, max_frames=5)
        h.remember({"objects": [{"id": "a"}]})
        h.remember({"objects": [{"id": "b"}]})
        recent = h.recent()
        assert len(recent) == 2
        assert recent[0]["objects"][0]["id"] == "a"

    def test_max_frames_cap(self):
        h = VisionHistory(retention_seconds=100.0, max_frames=3)
        for i in range(5):
            h.remember({"objects": [{"id": f"obj_{i}"}]})
        recent = h.recent()
        assert len(recent) == 3
        # oldest two dropped
        assert recent[0]["objects"][0]["id"] == "obj_2"
        assert recent[-1]["objects"][0]["id"] == "obj_4"

    def test_clear(self):
        h = VisionHistory()
        h.remember({"objects": []})
        h.clear()
        assert h.recent() == []


# ---------------------------------------------------------------------------
# make_stable_sort_vision
# ---------------------------------------------------------------------------

class TestMakeStableSortVision:
    def _obj(self, oid, cat="bolt", color="red", shape="hexagon",
             cx=100, cy=200, conf=0.9, depth=500):
        return {
            "id": oid, "category": cat, "color": color, "shape": shape,
            "name": f"{color} {shape} {cat}", "confidence": conf,
            "bbox": {"cx": cx, "cy": cy},
            "pixel": {"x": cx, "y": cy},
            "depth_mm": depth,
            "coordinates": [cx, cy, depth],
        }

    def test_empty_snapshots_falls_back_to_vision(self):
        vision = {"objects": [self._obj("a")]}
        out = make_stable_sort_vision({}, vision, snapshots=[], min_frames=1)
        # With one frame, min_required=1 → object survives
        assert len(out["objects"]) == 1
        assert out["snapshot"]["history_frames"] == 1

    def test_unstable_object_dropped(self):
        # 3 frames; object A in only 1 frame → dropped (min_required = 2 with ratio 0.5)
        vision = {"objects": []}
        snapshots = [
            {"objects": [self._obj("a"), self._obj("b", cy=300)]},
            {"objects": [self._obj("b", cy=300)]},
            {"objects": [self._obj("b", cy=300)]},
        ]
        out = make_stable_sort_vision({}, vision, snapshots,
                                      min_frames=2, stable_ratio=0.5)
        # b is in all 3 frames, a only in 1 → only b survives
        assert out["snapshot"]["dropped_unstable"] == 1
        ids = [o.get("id") for o in out["objects"]]
        # b's bucket ((category=bolt, color=red, shape=hexagon, name=..., bx=1, by=3))
        # is the same across all 3 frames so it stays
        assert "b" in ids or len(out["objects"]) == 1

    def test_targets_filter(self):
        # Filter to category=nut only
        cmd = {"targets": ["nut"]}
        vision = {"objects": []}
        snapshots = [{
            "objects": [
                self._obj("bolt1", cat="bolt"),
                self._obj("nut1", cat="nut"),
            ],
        }]
        out = make_stable_sort_vision(cmd, vision, snapshots, min_frames=1)
        ids = [o.get("id") for o in out["objects"]]
        assert "nut1" in ids
        assert "bolt1" not in ids

    def test_exclude_filter(self):
        cmd = {"exclude": ["red_hexagon_bolt"]}
        vision = {"objects": []}
        snapshots = [{
            "objects": [
                self._obj("a", color="red", shape="hexagon"),
                self._obj("b", color="blue", shape="hexagon", cx=300),
            ],
        }]
        out = make_stable_sort_vision(cmd, vision, snapshots, min_frames=1)
        ids = [o.get("id") for o in out["objects"]]
        assert "a" not in ids
        assert "b" in ids

    def test_snapshot_metadata_present(self):
        vision = {"objects": []}
        snapshots = [{"objects": [self._obj("a")]}]
        out = make_stable_sort_vision({}, vision, snapshots, min_frames=1,
                                      stable_ratio=0.7, history_seconds=3.0)
        snap = out["snapshot"]
        assert snap["frozen"] is True
        assert snap["source"] == "recent_vision_history"
        assert snap["history_seconds"] == 3.0
        assert snap["stable_ratio"] == 0.7
