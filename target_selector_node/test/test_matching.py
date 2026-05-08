"""Unit tests for target_selector_node.matching."""
import sys
from pathlib import Path

import pytest

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
COMMON_ROOT = PACKAGE_ROOT.parent / "common"
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(COMMON_ROOT))

from target_selector_node.matching import (   # noqa: E402
    command_text,
    infer_requested_categories,
    infer_requested_colors,
    infer_requested_shapes,
    is_pick_command,
    is_sort_command,
    score_target_object,
    select_command_target,
    target_message,
)


# ---------------------------------------------------------------------------
# command_text
# ---------------------------------------------------------------------------

class TestCommandText:
    def test_combines_text_fields(self):
        text = command_text({
            "raw_text": "빨간 볼트 가져와",
            "action": "pick",
            "targets": ["red_bolt"],
        })
        assert "빨간 볼트 가져와" in text
        assert "pick" in text
        assert "red bolt" in text  # underscore normalized

    def test_empty_command_returns_empty_string(self):
        assert command_text({}) == ""

    def test_lowercased(self):
        text = command_text({"raw_text": "Pick UP the BOLT"})
        assert text == "pick up the bolt"


# ---------------------------------------------------------------------------
# infer_requested_*
# ---------------------------------------------------------------------------

class TestInferColors:
    def test_korean_alias(self):
        colors = infer_requested_colors({"raw_text": "빨간 볼트"})
        assert colors == {"red"}

    def test_english(self):
        colors = infer_requested_colors({"raw_text": "blue and green nuts"})
        assert colors == {"blue", "green"}

    def test_explicit_field(self):
        colors = infer_requested_colors({"color": "yellow", "raw_text": ""})
        assert "yellow" in colors

    def test_empty(self):
        assert infer_requested_colors({"raw_text": "empty"}) == set()


class TestInferCategories:
    def test_targets_array(self):
        cats = infer_requested_categories({"targets": ["bolt", "nut"]})
        assert cats == {"bolt", "nut"}

    def test_korean_part_keyword(self):
        # "부품" expands to {bolt, nut}
        cats = infer_requested_categories({"raw_text": "부품 정리"})
        assert cats >= {"bolt", "nut"}

    def test_english_part_keyword(self):
        cats = infer_requested_categories({"raw_text": "sort all parts"})
        assert cats >= {"bolt", "nut"}

    def test_tool_alias(self):
        cats = infer_requested_categories({"raw_text": "공구 정리"})
        assert "tool" in cats


class TestInferShapes:
    def test_korean_alias(self):
        shapes = infer_requested_shapes({"raw_text": "육각 너트"})
        assert shapes == {"hexagon"}

    def test_explicit_field(self):
        shapes = infer_requested_shapes({"shape": "square"})
        assert "square" in shapes


# ---------------------------------------------------------------------------
# Pick / sort intent
# ---------------------------------------------------------------------------

class TestIsPickCommand:
    def test_action_pick(self):
        assert is_pick_command({"action": "pick"}) is True

    def test_action_grab(self):
        assert is_pick_command({"action": "grab"}) is True

    def test_korean_keyword(self):
        assert is_pick_command({"action": "sort", "raw_text": "빨간 볼트 잡아줘"}) is True

    def test_sort_action_no_pick_keyword(self):
        assert is_pick_command({"action": "sort", "raw_text": "정리해줘"}) is False


class TestIsSortCommand:
    def test_action_sort(self):
        assert is_sort_command({"action": "sort"}) is True

    def test_korean_keyword(self):
        assert is_sort_command({"action": "stop", "raw_text": "정리"}) is True


# ---------------------------------------------------------------------------
# score_target_object
# ---------------------------------------------------------------------------

class TestScoreTargetObject:
    def test_perfect_match(self):
        obj = {"category": "bolt", "color": "red", "shape": "hexagon", "confidence": 0.9}
        score = score_target_object(obj, {"red"}, {"bolt"}, {"hexagon"})
        # 10 (cat) + 5 (color) + 3 (shape) + 0.9 (conf) = 18.9
        assert score == pytest.approx(18.9, abs=1e-6)

    def test_category_mismatch_returns_none(self):
        obj = {"category": "nut", "color": "red", "shape": "hexagon"}
        assert score_target_object(obj, set(), {"bolt"}, set()) is None

    def test_color_mismatch_returns_none(self):
        obj = {"category": "bolt", "color": "blue", "shape": "hexagon", "name": "bolt"}
        assert score_target_object(obj, {"red"}, set(), set()) is None

    def test_shape_none_skips_check(self):
        # tool with shape=None should not fail shape constraint
        obj = {"category": "tool", "name": "hammer", "color": None, "shape": None, "confidence": 0.7}
        score = score_target_object(obj, set(), {"tool"}, {"square"})
        assert score is not None  # not rejected — shape is None so check skipped


# ---------------------------------------------------------------------------
# select_command_target
# ---------------------------------------------------------------------------

class TestSelectCommandTarget:
    def test_no_objects(self):
        assert select_command_target({"raw_text": "빨간 볼트"}, {"objects": []}) is None

    def test_no_constraints_returns_none(self):
        # No color/shape/category in command — should refuse to pick
        assert select_command_target({"raw_text": "do something"},
                                     {"objects": [{"category": "bolt"}]}) is None

    def test_picks_best_match(self):
        cmd = {"raw_text": "빨간 볼트 가져와", "action": "pick"}
        vision = {"objects": [
            {"id": "1", "category": "nut", "color": "red", "confidence": 0.9},
            {"id": "2", "category": "bolt", "color": "red", "confidence": 0.8},
            {"id": "3", "category": "bolt", "color": "blue", "confidence": 0.95},
        ]}
        target = select_command_target(cmd, vision)
        assert target["id"] == "2"  # bolt + red wins

    def test_all_objects_excluded_returns_none(self):
        # When the exclude removes every candidate, returns None.
        # Note: server.py's command_text concatenates exclude entries into the
        # text bag, so ``infer_requested_*`` *can* gain dimensions from exclude.
        # We preserve that behavior verbatim — testing here that wholesale
        # exclusion still yields None even after that bleed.
        cmd = {
            "raw_text": "볼트 잡아줘",
            "action": "pick",
            "exclude": ["bolt"],   # exclude all bolts
        }
        vision = {"objects": [
            {"id": "1", "category": "bolt", "color": "red", "confidence": 0.9},
            {"id": "2", "category": "bolt", "color": "blue", "confidence": 0.8},
        ]}
        assert select_command_target(cmd, vision) is None


# ---------------------------------------------------------------------------
# target_message
# ---------------------------------------------------------------------------

class TestTargetMessage:
    def test_pick_message(self):
        msg = target_message(
            {"action": "pick"},
            {"name": "red bolt", "confidence": 0.91},
        )
        assert "집기 대상" in msg
        assert "red bolt" in msg
        assert "0.91" in msg

    def test_sort_message(self):
        msg = target_message(
            {"action": "sort"},
            {"color": "red", "shape": "hexagon", "category": "bolt"},
        )
        assert "작업 대상" in msg
        assert "red" in msg and "hexagon" in msg and "bolt" in msg
