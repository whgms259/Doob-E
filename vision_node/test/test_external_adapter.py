"""Unit tests for vision_node.external_adapter."""
import sys
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
COMMON_ROOT = PACKAGE_ROOT.parent / "common"
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(COMMON_ROOT))

from vision_node.external_adapter import normalize_external_vision_payload   # noqa: E402


class TestNormalize:
    def test_empty_payload_returns_dict_with_defaults(self):
        out = normalize_external_vision_payload({})
        assert out["objects"] == []
        assert out["total_count"] == 0
        assert out["coordinate_frame"]
        assert out["coordinate_unit"]
        assert out["frame_id"] == out["coordinate_frame"]

    def test_object_id_synthesized_from_label(self):
        out = normalize_external_vision_payload({
            "objects": [
                {"class_name": "R_H_N", "coordinates": {"x": 0, "y": 0, "z": 0}},
            ],
        })
        assert out["objects"][0]["id"] == "red_hexagon_nut_001"
        assert out["objects"][0]["category"] == "nut"
        assert out["objects"][0]["color"] == "red"
        assert out["objects"][0]["shape"] == "hexagon"
        assert out["objects"][0]["name"] == "red hexagon nut"

    def test_existing_id_preserved(self):
        out = normalize_external_vision_payload({
            "objects": [
                {"id": "obj_x", "class_name": "R_H_N", "coordinates": {"x": 0, "y": 0, "z": 0}},
            ],
        })
        assert out["objects"][0]["id"] == "obj_x"

    def test_explicit_fields_override_parser(self):
        # Caller-provided color/shape/category not overwritten by label parser
        out = normalize_external_vision_payload({
            "objects": [{
                "class_name": "R_H_N",
                "color": "blue",
                "shape": "square",
                "category": "bolt",
                "coordinates": {"x": 0, "y": 0, "z": 0},
            }],
        })
        obj = out["objects"][0]
        assert obj["color"] == "blue"
        assert obj["shape"] == "square"
        assert obj["category"] == "bolt"

    def test_coordinate_frame_default_filled(self):
        out = normalize_external_vision_payload({
            "objects": [{"class_name": "R_H_N", "coordinates": {"x": 0, "y": 0, "z": 0}}],
        }, default_frame="custom_frame", default_unit="m")
        assert out["coordinate_frame"] == "custom_frame"
        assert out["coordinate_unit"] == "m"
        assert out["objects"][0]["coordinate_frame"] == "custom_frame"
        assert out["objects"][0]["coordinate_unit"] == "m"

    def test_coordinate_frame_from_payload_takes_priority(self):
        out = normalize_external_vision_payload({
            "coordinate_frame": "robot_base",
            "coordinate_unit": "mm",
            "objects": [],
        }, default_frame="should_not_use")
        assert out["coordinate_frame"] == "robot_base"

    def test_frame_id_alias_used_when_no_coordinate_frame(self):
        out = normalize_external_vision_payload({
            "frame_id": "from_frame_id",
            "objects": [],
        })
        assert out["coordinate_frame"] == "from_frame_id"

    def test_total_count_computed_when_missing(self):
        out = normalize_external_vision_payload({
            "objects": [
                {"id": "a", "class_name": "R_H_N", "coordinates": {"x": 0, "y": 0, "z": 0}},
                {"id": "b", "class_name": "B_T_N", "coordinates": {"x": 0, "y": 0, "z": 0}},
            ],
        })
        assert out["total_count"] == 2

    def test_total_count_explicit_preserved(self):
        out = normalize_external_vision_payload({
            "total_count": 99,
            "objects": [],
        })
        assert out["total_count"] == 99

    def test_hand_label_passthrough_with_id_synthesis(self):
        # Even ignored labels (HAND) get an id but their parsed fields stay None
        out = normalize_external_vision_payload({
            "objects": [{"class_name": "HAND", "coordinates": {"x": 0, "y": 0, "z": 0}}],
        })
        obj = out["objects"][0]
        # No category/color/shape inferred from HAND (it's ignored)
        assert obj.get("category") is None
        assert obj.get("color") is None
        # Id falls back to "object_001" because no color/category/name
        assert obj["id"] == "object_001"
