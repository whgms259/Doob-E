"""Unit tests for target_selector_node.target_payload."""
import sys
from pathlib import Path

import pytest

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
COMMON_ROOT = PACKAGE_ROOT.parent / "common"
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(COMMON_ROOT))

from target_selector_node.target_payload import (   # noqa: E402
    is_robot_base_frame,
    make_target_candidate,
    make_target_pose_preview,
)


class TestIsRobotBaseFrame:
    @pytest.mark.parametrize("frame", [
        "robot_base", "base", "dsr_base", "base_link", "robot",
        "ROBOT_BASE", "Robot_Base", "tf2/base_link",
    ])
    def test_recognizes_base_frames(self, frame):
        assert is_robot_base_frame(frame) is True

    @pytest.mark.parametrize("frame", [
        "camera_depth_optical_frame", "camera_color_optical_frame", "world",
        None, "",
    ])
    def test_rejects_non_base(self, frame):
        assert is_robot_base_frame(frame) is False


class TestMakeTargetPosePreview:
    def test_camera_frame_no_calibration(self, tmp_path):
        # Calibration file missing → robot_base_error set, camera coords preserved
        target = {
            "id": "obj_001",
            "coordinates": {"x": 100, "y": 200, "z": 500},
            "coordinate_frame": "camera_depth_optical_frame",
            "coordinate_unit": "mm",
        }
        preview = make_target_pose_preview(
            target,
            calibration_path=str(tmp_path / "missing.npy"),
        )
        assert preview["source"] == "camera"
        assert preview["camera_coordinates"] == {"x": 100, "y": 200, "z": 500}
        assert preview["robot_base_coordinates"] is None
        assert preview["robot_base_error"] == "calibration_file_missing"

    def test_already_in_robot_base(self, tmp_path):
        # source==robot_base → just rescale to mm, no transform attempted
        target = {
            "id": "obj_002",
            "coordinates": {"x": 0.4, "y": 0.1, "z": 0.3},   # in metres
            "coordinate_frame": "robot_base",
            "coordinate_unit": "m",
        }
        preview = make_target_pose_preview(
            target,
            calibration_path=str(tmp_path / "missing.npy"),  # not used
        )
        assert preview["source"] == "robot_base"
        assert preview["robot_base_coordinates"] == {
            "x": pytest.approx(400.0),
            "y": pytest.approx(100.0),
            "z": pytest.approx(300.0),
        }

    def test_no_coords(self, tmp_path):
        preview = make_target_pose_preview(
            {"id": "obj_003"},  # no coordinates
            calibration_path=str(tmp_path / "missing.npy"),
        )
        assert preview["camera_coordinates"] is None
        assert preview["robot_base_coordinates"] is None
        # No error because we never attempted transform
        assert "robot_base_error" not in preview


class TestMakeTargetCandidate:
    def test_basic_payload(self):
        cmd = {"command_id": "cmd_x", "raw_text": "빨간 볼트 잡아줘"}
        target = {
            "id": "red_bolt_001",
            "category": "bolt", "name": "red bolt", "color": "red", "shape": None,
            "confidence": 0.92,
        }
        preview = {
            "coordinate_frame": "camera_depth_optical_frame",
            "coordinate_unit": "mm",
            "camera_coordinates": {"x": 100, "y": 200, "z": 500},
            "camera_unit": "mm",
            "robot_base_coordinates": None,
            "robot_base_unit": "mm",
            "pixel": {"x": 320, "y": 240},
            "depth_mm": 500.0,
            "bbox": {"x_min": 300, "y_min": 220, "x_max": 340, "y_max": 260},
        }
        out = make_target_candidate(cmd, target, preview)
        assert out["topic"] == "/robot/target_candidate"
        assert out["command_id"] == "cmd_x"
        assert out["object_id"] == "red_bolt_001"
        assert out["category"] == "bolt"
        assert out["color"] == "red"
        assert out["confidence"] == 0.92
        assert out["camera_coordinates"] == {"x": 100, "y": 200, "z": 500}
