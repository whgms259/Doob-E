"""Unit tests for web_bridge_node.app_state."""
import sys
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE_ROOT))

from web_bridge_node.app_state import AppState   # noqa: E402


class TestAppStateBasic:
    def test_default_sections(self):
        s = AppState()
        snap = s.read()
        assert "vision" in snap
        assert "command" in snap
        assert "robot" in snap
        assert "voice" in snap
        assert snap["robot"]["state"] == "idle"

    def test_update_replaces_section(self):
        s = AppState()
        s.update("command", {"raw_text": "test", "action": "sort"})
        snap = s.read()
        assert snap["command"]["action"] == "sort"
        # Other sections untouched
        assert snap["robot"]["state"] == "idle"

    def test_read_returns_deep_copy(self):
        s = AppState()
        snap1 = s.read()
        snap1["robot"]["state"] = "tampered"
        snap2 = s.read()
        assert snap2["robot"]["state"] == "idle"   # original unaffected

    def test_read_section(self):
        s = AppState()
        robot = s.read_section("robot")
        assert robot["state"] == "idle"

    def test_read_section_missing_returns_empty_dict(self):
        s = AppState()
        assert s.read_section("nonexistent") == {}


class TestPatchHelpers:
    def test_patch_robot_merges(self):
        s = AppState()
        s.patch_robot({"state": "moving", "message": "approach"})
        snap = s.read_section("robot")
        assert snap["state"] == "moving"
        assert snap["message"] == "approach"
        # Existing fields preserved
        assert "task_progress" in snap

    def test_patch_voice_merges(self):
        s = AppState()
        s.patch_voice({"state": "listening", "wake_word": "두비"})
        snap = s.read_section("voice")
        assert snap["state"] == "listening"
        assert snap["wake_word"] == "두비"


class TestHeartbeats:
    def test_no_heartbeat_means_disconnected(self):
        s = AppState()
        conn = s.connection_state(robot_timeout_sec=2.0, depth_timeout_sec=2.0,
                                  heartbeat_topic="/joint_states")
        assert conn["robot_connected"] is False
        assert conn["depth_camera_online"] is False
        assert conn["robot_heartbeat_age_sec"] is None
        assert conn["depth_frame_age_sec"] is None
        assert conn["robot_heartbeat_topic"] == "/joint_states"

    def test_recent_heartbeat_means_connected(self):
        s = AppState()
        s.mark_robot_heartbeat()
        s.mark_depth_frame()
        conn = s.connection_state(robot_timeout_sec=10.0, depth_timeout_sec=10.0,
                                  heartbeat_topic="/joint_states")
        assert conn["robot_connected"] is True
        assert conn["depth_camera_online"] is True
        assert conn["robot_heartbeat_age_sec"] is not None
        assert conn["robot_heartbeat_age_sec"] >= 0
