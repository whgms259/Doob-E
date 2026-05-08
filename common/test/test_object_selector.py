"""Unit tests for common.object_selector."""
import pytest

from common.object_selector import (
    object_is_excluded,
    object_matches_selector,
    parse_selector,
)


# ---------------------------------------------------------------------------
# parse_selector
# ---------------------------------------------------------------------------

class TestParseSelector:
    def test_empty_returns_empty_dict(self):
        assert parse_selector("") == {}
        assert parse_selector(None) == {}

    def test_single_color_token(self):
        assert parse_selector("red") == {"color": "red"}

    def test_single_shape_token(self):
        assert parse_selector("hexagon") == {"shape": "hexagon"}

    def test_single_category_token(self):
        assert parse_selector("nut") == {"category": "nut"}

    def test_full_three_dimension(self):
        assert parse_selector("yellow_square_nut") == {
            "color": "yellow",
            "shape": "square",
            "category": "nut",
        }

    def test_color_plus_category(self):
        # README example: "red_nut" — 빨강 너트 (모양 무관)
        assert parse_selector("red_nut") == {"color": "red", "category": "nut"}

    def test_color_plus_shape(self):
        # README example: "yellow_square" — 노랑 사각 (종류 무관)
        assert parse_selector("yellow_square") == {"color": "yellow", "shape": "square"}

    def test_tool_with_name(self):
        assert parse_selector("tool_hammer") == {"category": "tool", "name": "hammer"}
        assert parse_selector("tool_box_end") == {"category": "tool", "name": "box_end"}

    def test_tool_alone_is_just_category(self):
        # "tool" without name → category only
        assert parse_selector("tool") == {"category": "tool"}

    def test_korean_aliases(self):
        assert parse_selector("빨간") == {"color": "red"}
        assert parse_selector("육각") == {"shape": "hexagon"}
        assert parse_selector("너트") == {"category": "nut"}

    def test_space_and_dash_normalization(self):
        assert parse_selector("red bolt") == {"color": "red", "category": "bolt"}
        assert parse_selector("red-bolt") == {"color": "red", "category": "bolt"}

    def test_unknown_tokens_are_ignored(self):
        assert parse_selector("purple_octagon") == {}


# ---------------------------------------------------------------------------
# object_matches_selector
# ---------------------------------------------------------------------------

class TestObjectMatchesSelector:
    def setup_method(self):
        self.red_hex_bolt = {"id": "obj_001", "category": "bolt", "color": "red", "shape": "hexagon"}
        self.blue_sq_nut = {"id": "obj_002", "category": "nut", "color": "blue", "shape": "square"}
        self.hammer = {"id": "obj_003", "category": "tool", "name": "hammer", "color": None, "shape": None}

    def test_empty_selector_never_matches(self):
        assert object_matches_selector(self.red_hex_bolt, {}) is False

    def test_color_only_matches(self):
        assert object_matches_selector(self.red_hex_bolt, {"color": "red"}) is True
        assert object_matches_selector(self.blue_sq_nut, {"color": "red"}) is False

    def test_full_three_dimension(self):
        sel = {"color": "red", "shape": "hexagon", "category": "bolt"}
        assert object_matches_selector(self.red_hex_bolt, sel) is True
        assert object_matches_selector(self.blue_sq_nut, sel) is False

    def test_tool_with_name_matches(self):
        sel = {"category": "tool", "name": "hammer"}
        assert object_matches_selector(self.hammer, sel) is True

    def test_tool_with_wrong_name(self):
        sel = {"category": "tool", "name": "wrench"}
        assert object_matches_selector(self.hammer, sel) is False

    def test_shape_none_skips_constraint(self):
        # Tool's shape is None — selector's shape constraint is skipped, not failed.
        # This preserves prior behaviour (sort_node and server.py both implemented this).
        sel = {"category": "tool", "shape": "hexagon"}
        assert object_matches_selector(self.hammer, sel) is True


# ---------------------------------------------------------------------------
# object_is_excluded — Interface 2 ``exclude`` field semantics
# ---------------------------------------------------------------------------

class TestObjectIsExcluded:
    def setup_method(self):
        self.red_hex_bolt = {"id": "1", "category": "bolt", "color": "red", "shape": "hexagon"}
        self.blue_sq_nut = {"id": "2", "category": "nut", "color": "blue", "shape": "square"}
        self.yellow_sq_nut = {"id": "3", "category": "nut", "color": "yellow", "shape": "square"}
        self.hammer = {"id": "4", "category": "tool", "name": "hammer", "color": None, "shape": None}

    def test_empty_or_none_list(self):
        assert object_is_excluded(self.red_hex_bolt, []) is False
        assert object_is_excluded(self.red_hex_bolt, None) is False

    def test_full_label_excludes_only_exact_match(self):
        # README example: "yellow_square_nut" — only that one is excluded
        excl = ["yellow_square_nut"]
        assert object_is_excluded(self.yellow_sq_nut, excl) is True
        assert object_is_excluded(self.blue_sq_nut, excl) is False
        assert object_is_excluded(self.red_hex_bolt, excl) is False

    def test_single_color_excludes_all_of_that_color(self):
        # README example: "red" — 빨강 모두 (모양·종류 무관)
        excl = ["red"]
        assert object_is_excluded(self.red_hex_bolt, excl) is True
        assert object_is_excluded(self.blue_sq_nut, excl) is False

    def test_two_dimension_combo(self):
        # README example: "red_nut" — 빨강 너트 (모양 any)
        excl = ["red_nut"]
        red_sq_nut = {"id": "x", "category": "nut", "color": "red", "shape": "square"}
        red_hex_nut = {"id": "y", "category": "nut", "color": "red", "shape": "hexagon"}
        assert object_is_excluded(red_sq_nut, excl) is True
        assert object_is_excluded(red_hex_nut, excl) is True
        assert object_is_excluded(self.red_hex_bolt, excl) is False  # bolt not nut
        assert object_is_excluded(self.blue_sq_nut, excl) is False  # blue not red

    def test_category_excludes_whole_category(self):
        excl = ["nut"]
        assert object_is_excluded(self.blue_sq_nut, excl) is True
        assert object_is_excluded(self.yellow_sq_nut, excl) is True
        assert object_is_excluded(self.red_hex_bolt, excl) is False

    def test_tool_specific(self):
        excl = ["tool_hammer"]
        assert object_is_excluded(self.hammer, excl) is True
        wrench = {"id": "w", "category": "tool", "name": "wrench"}
        assert object_is_excluded(wrench, excl) is False

    def test_multiple_exclude_entries_or(self):
        excl = ["red", "blue_square_nut"]
        assert object_is_excluded(self.red_hex_bolt, excl) is True
        assert object_is_excluded(self.blue_sq_nut, excl) is True
        assert object_is_excluded(self.yellow_sq_nut, excl) is False
