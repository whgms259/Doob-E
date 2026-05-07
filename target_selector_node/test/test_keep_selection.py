"""Unit tests for target_selector_node.keep_selection."""
import sys
from pathlib import Path

import pytest

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
COMMON_ROOT = PACKAGE_ROOT.parent / "common"
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(COMMON_ROOT))

from target_selector_node.keep_selection import (   # noqa: E402
    apply_keep_selection,
    format_shortage_message,
)


def _bolt(oid, color="green", confidence=0.8):
    return {
        "id": oid, "category": "bolt", "color": color, "shape": None,
        "name": f"{color} bolt", "confidence": confidence,
    }


class TestApplyKeepSelection:
    def test_no_keep_rules_passes_all_to_sortable(self):
        vision = {"objects": [_bolt("a"), _bolt("b")]}
        out = apply_keep_selection(vision, {})
        assert len(out["sortable_objects"]) == 2
        assert out["kept_objects"] == []
        assert out["shortages"] == []

    def test_simple_keep_rule(self):
        vision = {"objects": [_bolt("a", confidence=0.9), _bolt("b", confidence=0.8), _bolt("c", confidence=0.7)]}
        cmd = {"keep": [{"selector": "green_bolt", "count": 2}]}
        out = apply_keep_selection(vision, cmd)
        # Top 2 by confidence kept
        kept_ids = {o["id"] for o in out["kept_objects"]}
        assert kept_ids == {"a", "b"}
        # Remaining is sortable
        assert [o["id"] for o in out["sortable_objects"]] == ["c"]
        assert out["shortages"] == []

    def test_locked_ids_priority_over_confidence(self):
        # Lock 'b' even though 'a' has higher confidence
        vision = {"objects": [_bolt("a", confidence=0.9), _bolt("b", confidence=0.8), _bolt("c", confidence=0.7)]}
        cmd = {"keep": [{"selector": "green_bolt", "count": 1}]}
        out = apply_keep_selection(vision, cmd, locked_kept_ids=["b"])
        kept_ids = {o["id"] for o in out["kept_objects"]}
        assert kept_ids == {"b"}

    def test_shortage_reported(self):
        vision = {"objects": [_bolt("a")]}
        cmd = {"keep": [{"selector": "green_bolt", "count": 3}]}
        out = apply_keep_selection(vision, cmd)
        assert len(out["kept_objects"]) == 1
        assert out["shortages"] == [{
            "selector": "green_bolt",
            "required": 3,
            "matched": 1,
            "deficit": 2,
        }]

    def test_zero_count_rule_ignored(self):
        vision = {"objects": [_bolt("a")]}
        cmd = {"keep": [{"selector": "green_bolt", "count": 0}]}
        out = apply_keep_selection(vision, cmd)
        assert out["kept_objects"] == []
        assert len(out["sortable_objects"]) == 1

    def test_invalid_rule_skipped(self):
        vision = {"objects": [_bolt("a")]}
        cmd = {"keep": [
            "not_a_dict",                           # skipped — not a dict
            {"selector": None, "count": 1},        # skipped — no selector
            {"selector": "purple_octagon", "count": 1},  # skipped — empty selector parse
        ]}
        out = apply_keep_selection(vision, cmd)
        assert out["kept_objects"] == []

    def test_kept_ids_returned_for_next_iteration(self):
        vision = {"objects": [_bolt("a", confidence=0.9), _bolt("b", confidence=0.8)]}
        cmd = {"keep": [{"selector": "green_bolt", "count": 1}]}
        out = apply_keep_selection(vision, cmd)
        assert out["kept_ids"] == ["a"]


class TestFormatShortageMessage:
    def test_empty_returns_empty_string(self):
        assert format_shortage_message([]) == ""

    def test_single(self):
        msg = format_shortage_message([{"selector": "green_bolt", "deficit": 2}])
        assert "green_bolt 2개 부족" in msg
        assert "추가 후 자동 시작" in msg

    def test_multiple_joined(self):
        msg = format_shortage_message([
            {"selector": "green_bolt", "deficit": 2},
            {"selector": "tool_hammer", "deficit": 1},
        ])
        assert "green_bolt 2개 부족" in msg
        assert "tool_hammer 1개 부족" in msg
        assert " · " in msg
