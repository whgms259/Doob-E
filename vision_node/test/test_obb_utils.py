"""Unit tests for vision_node.obb_utils."""
import sys
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE_ROOT))

from vision_node import obb_utils   # noqa: E402
from vision_node.obb_utils import normalize_grasp_yaw_deg   # noqa: E402


class TestNormalizeGraspYaw:
    def setup_method(self):
        # Reset module-level config to a known baseline for each test
        obb_utils.OBB_GRASP_ENABLE = {"tool", "bolt"}
        obb_utils.OBB_FINGER_PERP = True
        obb_utils.OBB_YAW_OFFSET_DEG = 0.0
        obb_utils.OBB_MAX_DELTA_DEG = 90.0
        obb_utils.OBB_TOOL_FLIP_180 = set()

    def test_none_angle_returns_none(self):
        assert normalize_grasp_yaw_deg(None, "bolt") is None

    def test_disabled_category_returns_none(self):
        # nut is not in OBB_GRASP_ENABLE by default
        assert normalize_grasp_yaw_deg(45.0, "nut") is None

    def test_enabled_category_with_finger_perp(self):
        # 0° + 90° (finger perp) → 90°, then wrap into [-90,90) → -90
        assert normalize_grasp_yaw_deg(0.0, "bolt") == -90.0

    def test_no_finger_perp(self):
        obb_utils.OBB_FINGER_PERP = False
        assert normalize_grasp_yaw_deg(0.0, "bolt") == 0.0

    def test_yaw_offset_added(self):
        obb_utils.OBB_FINGER_PERP = False
        obb_utils.OBB_YAW_OFFSET_DEG = 10.0
        assert normalize_grasp_yaw_deg(0.0, "bolt") == 10.0

    def test_wraps_into_negative_quadrant(self):
        obb_utils.OBB_FINGER_PERP = False
        # 100° → wrap → 100° - 180° = -80°
        assert normalize_grasp_yaw_deg(100.0, "bolt") == -80.0

    def test_clamp_to_max_delta(self):
        obb_utils.OBB_FINGER_PERP = False
        obb_utils.OBB_MAX_DELTA_DEG = 30.0
        # 50° wraps to 50, then clamped to 30
        assert normalize_grasp_yaw_deg(50.0, "bolt") == 30.0

    def test_tool_flip_180(self):
        obb_utils.OBB_FINGER_PERP = False
        obb_utils.OBB_TOOL_FLIP_180 = {"driver"}
        # 0° + 180° flip = 180°
        assert normalize_grasp_yaw_deg(0.0, "tool", "driver") == 180.0

    def test_tool_flip_case_insensitive(self):
        obb_utils.OBB_FINGER_PERP = False
        obb_utils.OBB_TOOL_FLIP_180 = {"driver"}
        assert normalize_grasp_yaw_deg(0.0, "tool", "DRIVER") == 180.0

    def test_rounded_to_two_decimals(self):
        obb_utils.OBB_FINGER_PERP = False
        obb_utils.OBB_YAW_OFFSET_DEG = 0.123456
        assert normalize_grasp_yaw_deg(0.0, "bolt") == 0.12
