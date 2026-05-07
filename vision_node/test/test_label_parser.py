"""Unit tests for vision_node.label_parser."""
import sys
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
COMMON_ROOT = PACKAGE_ROOT.parent / "common"
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(COMMON_ROOT))

from vision_node.label_parser import (   # noqa: E402
    SUNGYU_TOOL_NAMES,
    make_detection_id,
    parse_detection_label,
    split_detection_label,
)


# ---------------------------------------------------------------------------
# parse_detection_label
# ---------------------------------------------------------------------------

class TestSungyuCompound:
    def test_red_hexagon_nut(self):
        result = parse_detection_label("R_H_N")
        assert result["ignored"] is False
        assert result["color"] == "red"
        assert result["shape"] == "hexagon"
        assert result["category"] == "nut"
        assert result["name"] == "red hexagon nut"
        assert result["label_schema"] == "sungyu_compound"

    def test_blue_triangle_nut(self):
        result = parse_detection_label("B_T_N")
        assert result["color"] == "blue"
        assert result["shape"] == "triangle"
        assert result["category"] == "nut"

    def test_red_bolt_z_shape(self):
        # Z is the bolt-only shape sentinel (no meaningful shape)
        result = parse_detection_label("R_Z_B")
        assert result["ignored"] is False
        assert result["color"] == "red"
        assert result["shape"] is None
        assert result["category"] == "bolt"
        assert result["name"] == "red bolt"

    def test_numeric_prefix_stripped(self):
        # "01_R_R_N" → "R_R_N" → red square nut
        result = parse_detection_label("01_R_R_N")
        assert result["color"] == "red"
        assert result["shape"] == "square"
        assert result["category"] == "nut"

    def test_lowercase_normalized(self):
        result = parse_detection_label("r_h_n")
        assert result["color"] == "red"
        assert result["shape"] == "hexagon"
        assert result["category"] == "nut"


class TestSungyuTool:
    def test_hammer(self):
        result = parse_detection_label("HAMMER")
        assert result["category"] == "tool"
        assert result["name"] == "hammer"
        assert result["color"] is None
        assert result["shape"] is None
        assert result["label_schema"] == "sungyu_tool"

    def test_box_end_variants(self):
        for variant in ("BOX-END", "BOXEND", "BOX_END"):
            result = parse_detection_label(variant)
            assert result["name"] == "box_end"
            assert result["category"] == "tool"

    def test_pliers_aliased(self):
        assert parse_detection_label("PLIERS")["name"] == "plier"
        assert parse_detection_label("PLIER")["name"] == "plier"

    def test_all_tool_codes_known(self):
        # Sanity check — should match the seven tools from sungyu README §4
        expected_names = {"hammer", "box_end", "plier", "driver", "monkey"}
        actual_names = set(SUNGYU_TOOL_NAMES.values())
        assert actual_names == expected_names


class TestIgnored:
    def test_hand_filtered(self):
        # 사람 손 감지 — sort/pick 대상에서 제외
        assert parse_detection_label("HAND")["ignored"] is True

    def test_hand_with_prefix(self):
        assert parse_detection_label("01_HAND")["ignored"] is True

    def test_background_filtered(self):
        assert parse_detection_label("BACKGROUND")["ignored"] is True

    def test_empty_label_ignored(self):
        assert parse_detection_label("")["ignored"] is True
        assert parse_detection_label(None)["ignored"] is True


class TestTextFallback:
    def test_english_three_word(self):
        result = parse_detection_label("red hexagon bolt")
        assert result["color"] == "red"
        assert result["shape"] == "hexagon"
        assert result["category"] == "bolt"
        assert result["label_schema"] == "text"

    def test_korean_alias(self):
        result = parse_detection_label("빨간 너트")
        assert result["color"] == "red"
        assert result["category"] == "nut"

    def test_unknown_falls_back_to_last_token(self):
        result = parse_detection_label("widget")
        assert result["category"] == "widget"   # last token
        assert result["ignored"] is False


class TestSchemaStrictMode:
    def test_sungyu_nut_drops_malformed_compound(self):
        # In strict sungyu_nut mode, a 3-part token that doesn't match codes is dropped
        result = parse_detection_label("X_Q_Z", label_schema="sungyu_nut")
        assert result["ignored"] is True

    def test_auto_falls_through_to_text(self):
        # Default schema falls through to text fallback
        result = parse_detection_label("X_Q_Z", label_schema="auto")
        assert result["ignored"] is False


# ---------------------------------------------------------------------------
# split_detection_label
# ---------------------------------------------------------------------------

class TestSplitDetectionLabel:
    def test_returns_color_and_category(self):
        color, category = split_detection_label("R_H_N")
        assert color == "red"
        assert category == "nut"


# ---------------------------------------------------------------------------
# make_detection_id
# ---------------------------------------------------------------------------

class TestMakeDetectionId:
    def test_full_three_dim(self):
        assert make_detection_id("red", "nut", 1, "hexagon") == "red_hexagon_nut_001"

    def test_bolt_no_shape(self):
        assert make_detection_id("blue", "bolt", 5, None) == "blue_bolt_005"

    def test_tool_uses_name(self):
        assert make_detection_id(None, "tool", 2, None, "hammer") == "tool_hammer_002"

    def test_tool_lowercase_underscore(self):
        assert make_detection_id(None, "tool", 1, None, "Box End") == "tool_box_end_001"

    def test_unknown_falls_back_to_object(self):
        assert make_detection_id(None, None, 7) == "object_007"

    def test_index_zero_padded_3_digits(self):
        assert make_detection_id("red", "bolt", 9) == "red_bolt_009"
        assert make_detection_id("red", "bolt", 999) == "red_bolt_999"
