"""Unit tests for target_selector_node.sort_payload."""
import sys
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
COMMON_ROOT = PACKAGE_ROOT.parent / "common"
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(COMMON_ROOT))

from target_selector_node.sort_payload import (   # noqa: E402
    make_sort_task,
    summarize_object_categories,
)


class TestSummarizeObjectCategories:
    def test_basic_counts(self):
        out = summarize_object_categories([
            {"category": "bolt"},
            {"category": "bolt"},
            {"category": "nut"},
            {"category": "tool"},
        ])
        assert out == {"bolt": 2, "nut": 1, "tool": 1, "total": 4}

    def test_unknown_category(self):
        out = summarize_object_categories([
            {"category": "bolt"},
            {"category": "mystery"},
            {},  # no category
        ])
        # Mystery and "unknown" both counted
        assert out["bolt"] == 1
        assert out["total"] == 3

    def test_empty(self):
        out = summarize_object_categories([])
        assert out["total"] == 0
        assert out["bolt"] == 0


class TestMakeSortTask:
    def test_topic_and_command_attached(self, tmp_path):
        # Use missing calibration to keep target_pose_preview cheap
        vision = {
            "objects": [
                {"id": "a", "category": "bolt", "color": "red",
                 "coordinate_frame": "robot_base", "coordinate_unit": "mm",
                 "coordinates": {"x": 100, "y": 0, "z": 200}},
            ],
            "snapshot": {"frozen": True},
        }
        cmd = {"command_id": "cmd_test", "raw_text": "정리해줘", "action": "sort"}
        task = make_sort_task(cmd, vision)
        assert task["topic"] == "/robot/sort_task"
        assert task["command"] is cmd  # passed through
        assert task["snapshot"] == {"frozen": True}
        assert task["vision"]["total_count"] == 1
        # target_pose_preview attached
        assert task["vision"]["objects"][0]["target_pose_preview"] is not None

    def test_excluded_objects_filtered(self, tmp_path):
        vision = {
            "objects": [
                {"id": "a", "category": "bolt", "color": "red", "shape": "hexagon",
                 "coordinate_frame": "robot_base", "coordinate_unit": "mm",
                 "coordinates": {"x": 0, "y": 0, "z": 0}},
                {"id": "b", "category": "bolt", "color": "blue", "shape": "hexagon",
                 "coordinate_frame": "robot_base", "coordinate_unit": "mm",
                 "coordinates": {"x": 100, "y": 0, "z": 0}},
            ],
        }
        cmd = {"exclude": ["red_hexagon_bolt"]}
        task = make_sort_task(cmd, vision)
        ids = [o["id"] for o in task["vision"]["objects"]]
        assert ids == ["b"]
        assert task["vision"]["total_count"] == 1
