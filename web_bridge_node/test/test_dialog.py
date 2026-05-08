"""Unit tests for web_bridge_node.dialog (dialog state derivation)."""
import sys
from pathlib import Path

import pytest

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(PACKAGE_ROOT.parent / "common"))
sys.path.insert(0, str(PACKAGE_ROOT.parent / "target_selector_node"))

from web_bridge_node.dialog import derive_dialog_state   # noqa: E402


def _bolt(oid="b1", color="red", shape="hexagon", confidence=0.9):
    return {
        "id": oid, "category": "bolt", "color": color, "shape": shape,
        "name": f"{color} {shape} bolt", "confidence": confidence,
        "coordinate_frame": "robot_base", "coordinate_unit": "mm",
        "coordinates": {"x": 100, "y": 0, "z": 200},
    }


class TestPickBranch:
    def test_pick_with_match_yields_target_locked(self):
        cmd = {"command_id": "c1", "action": "pick", "raw_text": "빨간 볼트 잡아줘"}
        vision = {"objects": [_bolt()]}
        out = derive_dialog_state(cmd, vision)
        assert out is not None
        assert out["state"] == "target_locked"
        assert out["current_target_id"] == "b1"
        assert "잡" in out["message"] or "선택" in out["message"]

    def test_pick_without_match_yields_waiting_target(self):
        cmd = {"command_id": "c1", "action": "pick", "raw_text": "노란 볼트 잡아줘"}
        vision = {"objects": [_bolt(color="red")]}  # no yellow
        out = derive_dialog_state(cmd, vision)
        assert out["state"] == "waiting_target"
        assert out["current_target_id"] is None

    def test_target_preview_when_not_pick_keyword(self):
        # Sort action but match found and no pick keyword in text — preview state
        cmd = {"command_id": "c1", "action": "sort", "raw_text": "빨간 볼트"}
        vision = {"objects": [_bolt()]}
        out = derive_dialog_state(cmd, vision)
        # Note: server.py routes sort cmd through the sort branch; only when not
        # is_pick AND not is_sort would preview happen. This is a sort cmd → sort branch.
        assert out["state"] in {"target_preview", "sort_requested"}


class TestSortBranch:
    def test_sort_no_keep_yields_sort_requested(self):
        cmd = {
            "command_id": "c1", "action": "sort", "raw_text": "정리해줘",
            "targets": ["bolt"], "keep": [],
        }
        vision = {"objects": [_bolt()]}
        out = derive_dialog_state(cmd, vision)
        assert out is not None
        assert out["state"] == "sort_requested"
        assert "정리 대상" in out["message"]
        assert out["target_pose_preview"]["frozen"] is True

    def test_sort_with_shortage_yields_pending_items(self):
        cmd = {
            "command_id": "c1", "action": "sort", "raw_text": "정리",
            "targets": ["bolt"],
            "keep": [{"selector": "green_bolt", "count": 5}],
        }
        # only 1 green bolt available → shortage of 4
        vision = {"objects": [_bolt(color="green")]}
        out = derive_dialog_state(cmd, vision)
        assert out["state"] == "sort_pending_items"
        assert "부족" in out["message"]
        assert out["target_pose_preview"]["frozen"] is False
        assert len(out["target_pose_preview"]["shortages"]) == 1


class TestEdgeCases:
    def test_no_command_returns_none(self):
        assert derive_dialog_state(None, {"objects": []}) is None

    def test_empty_command_returns_none(self):
        assert derive_dialog_state({}, {"objects": []}) is None

    def test_no_vision_handled(self):
        cmd = {"command_id": "c1", "action": "pick", "raw_text": "빨간 볼트 잡아줘"}
        out = derive_dialog_state(cmd, None)
        # No vision → no target → waiting_target (since pick command)
        assert out is not None
        assert out["state"] == "waiting_target"
