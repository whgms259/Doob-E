"""Unit tests for web_bridge_node.voice_state."""
import sys
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE_ROOT))

from web_bridge_node.voice_state import make_voice_update   # noqa: E402


class TestMakeVoiceUpdate:
    def test_default_event_id_zero(self):
        out = make_voice_update("recording", current={})
        assert out["state"] == "recording"
        assert out["event_id"] == 0
        assert out["wake_word"] == "두비야"

    def test_detected_bumps_event_id(self):
        out = make_voice_update("detected", current={"event_id": 5})
        assert out["event_id"] == 6   # bumped

    def test_other_states_preserve_event_id(self):
        out = make_voice_update("transcribing", current={"event_id": 5})
        assert out["event_id"] == 5

    def test_extra_kwargs_added(self):
        out = make_voice_update("error", current={}, error="empty_audio")
        assert out["error"] == "empty_audio"

    def test_topic_field_set(self):
        out = make_voice_update("idle", current={})
        assert out["topic"] == "/voice/wake_word"
