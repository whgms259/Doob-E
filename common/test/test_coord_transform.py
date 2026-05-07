"""Unit tests for common.coord_transform."""
import os
import tempfile

import numpy as np
import pytest

from common.coord_transform import (
    coordinate_unit_scale,
    coordinates_to_mm,
    get_robot_pose_matrix,
    transform_camera_to_base,
)


class TestCoordinateUnitScale:
    def test_mm_default(self):
        assert coordinate_unit_scale("mm") == 1.0
        assert coordinate_unit_scale(None) == 1.0
        assert coordinate_unit_scale("") == 1.0

    def test_meter_variants(self):
        assert coordinate_unit_scale("m") == 1000.0
        assert coordinate_unit_scale("meter") == 1000.0
        assert coordinate_unit_scale("METERS") == 1000.0

    def test_centimeter_variants(self):
        assert coordinate_unit_scale("cm") == 10.0
        assert coordinate_unit_scale("centimeter") == 10.0

    def test_unknown_falls_back_to_mm(self):
        assert coordinate_unit_scale("furlong") == 1.0


class TestCoordinatesToMm:
    def test_mm_passes_through(self):
        out = coordinates_to_mm({"x": 100, "y": -50, "z": 200}, "mm")
        assert out == {"x": 100.0, "y": -50.0, "z": 200.0}

    def test_meter_scales(self):
        out = coordinates_to_mm({"x": 0.1, "y": 0.2, "z": 0.5}, "m")
        assert out == pytest.approx({"x": 100.0, "y": 200.0, "z": 500.0})

    def test_cm_scales(self):
        out = coordinates_to_mm({"x": 1, "y": 2, "z": 3}, "cm")
        assert out == pytest.approx({"x": 10.0, "y": 20.0, "z": 30.0})


class TestRobotPoseMatrix:
    def test_identity_pose(self):
        # Zero translation + zero rotation → identity-ish (translation column zero)
        m = get_robot_pose_matrix(0, 0, 0, 0, 0, 0)
        assert m.shape == (4, 4)
        np.testing.assert_allclose(m[:3, :3], np.eye(3))
        np.testing.assert_allclose(m[:3, 3], [0, 0, 0])
        assert m[3, 3] == 1.0

    def test_translation_only(self):
        m = get_robot_pose_matrix(100, 200, 300, 0, 0, 0)
        np.testing.assert_allclose(m[:3, 3], [100, 200, 300])

    def test_zyz_rotation_90deg_x_axis(self):
        # ZYZ Euler (0, 0, 90): rotates about Z by 90°
        m = get_robot_pose_matrix(0, 0, 0, 90, 0, 0)
        # Rotating (1,0,0) by 90° around Z → (0,1,0)
        rotated = m[:3, :3] @ np.array([1, 0, 0])
        np.testing.assert_allclose(rotated, [0, 1, 0], atol=1e-10)


class TestTransformCameraToBase:
    def test_identity_calibration_identity_pose(self, tmp_path):
        # gripper-to-camera = identity, gripper at origin → camera point passes through
        calib_path = tmp_path / "T_gripper2camera.npy"
        np.save(calib_path, np.eye(4))

        out = transform_camera_to_base(
            camera_coords={"x": 100, "y": 200, "z": 300},
            robot_pose=(0, 0, 0, 0, 0, 0),
            gripper_to_camera_path=str(calib_path),
            coordinate_unit="mm",
        )
        assert out == {"x": 100.0, "y": 200.0, "z": 300.0}

    def test_translation_offset(self, tmp_path):
        # gripper-to-camera = identity, gripper at (50,0,0) base
        # → camera point (10,0,0) in camera frame should land at (60,0,0) base
        calib_path = tmp_path / "T_gripper2camera.npy"
        np.save(calib_path, np.eye(4))

        out = transform_camera_to_base(
            camera_coords={"x": 10, "y": 0, "z": 0},
            robot_pose=(50, 0, 0, 0, 0, 0),
            gripper_to_camera_path=str(calib_path),
            coordinate_unit="mm",
        )
        assert out == {"x": 60.0, "y": 0.0, "z": 0.0}

    def test_meter_input_scales_correctly(self, tmp_path):
        calib_path = tmp_path / "T_gripper2camera.npy"
        np.save(calib_path, np.eye(4))

        out = transform_camera_to_base(
            camera_coords={"x": 0.1, "y": 0.2, "z": 0.3},  # in metres
            robot_pose=(0, 0, 0, 0, 0, 0),
            gripper_to_camera_path=str(calib_path),
            coordinate_unit="m",
        )
        # 0.1m → 100mm
        assert out == {"x": 100.0, "y": 200.0, "z": 300.0}
