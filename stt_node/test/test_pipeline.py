"""Unit tests for stt_node.pipeline (no rclpy / openai dependency)."""
import os
import sys
from pathlib import Path

import pytest

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
COMMON_ROOT = PACKAGE_ROOT.parent / "common"
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(COMMON_ROOT))

from stt_node.pipeline import (   # noqa: E402
    delete_audio,
    extract_audio_path,
    is_audio_file_readable,
    validate_command_payload,
)


# ---------------------------------------------------------------------------
# extract_audio_path
# ---------------------------------------------------------------------------

class TestExtractAudioPath:
    def test_valid_payload(self):
        path = extract_audio_path({
            "topic": "/voice/wake_word",
            "wake_word": "두비야",
            "audio_path": "/tmp/doobe_wake_abc.wav",
            "duration_sec": 5.0,
            "audio_format": {"sample_rate": 16000, "channels": 1, "encoding": "pcm_s16le"},
        })
        assert path == "/tmp/doobe_wake_abc.wav"

    def test_missing_audio_path_returns_none(self):
        assert extract_audio_path({
            "wake_word": "두비",
            "audio_path": None,
        }) is None

    def test_empty_audio_path_returns_none(self):
        assert extract_audio_path({"wake_word": "두비", "audio_path": ""}) is None
        assert extract_audio_path({"wake_word": "두비", "audio_path": "   "}) is None

    def test_missing_wake_word_returns_none(self):
        # WakeWordEvent.from_dict requires wake_word — malformed payload
        assert extract_audio_path({"audio_path": "/tmp/x.wav"}) is None

    def test_completely_malformed(self):
        assert extract_audio_path({}) is None
        assert extract_audio_path({"random": "stuff"}) is None


# ---------------------------------------------------------------------------
# is_audio_file_readable
# ---------------------------------------------------------------------------

class TestIsAudioFileReadable:
    def test_existing_nonempty(self, tmp_path):
        p = tmp_path / "ok.wav"
        p.write_bytes(b"some audio data")
        assert is_audio_file_readable(str(p)) is True

    def test_missing(self, tmp_path):
        assert is_audio_file_readable(str(tmp_path / "missing.wav")) is False

    def test_empty(self, tmp_path):
        p = tmp_path / "empty.wav"
        p.write_bytes(b"")
        assert is_audio_file_readable(str(p)) is False


# ---------------------------------------------------------------------------
# validate_command_payload
# ---------------------------------------------------------------------------

class TestValidateCommandPayload:
    def test_valid_sort_with_keep(self):
        cmd = validate_command_payload({
            "topic": "/system/command",
            "command_id": "cmd_test",
            "raw_text": "초록 볼트 2개 남기고 정리",
            "action": "sort",
            "primary_criteria": None,
            "targets": ["bolt", "nut", "tool"],
            "exclude": [],
            "keep": [{"selector": "green_bolt", "count": 2}],
            "destinations": None,
        })
        assert cmd is not None
        assert cmd.action == "sort"
        assert len(cmd.keep) == 1
        assert cmd.keep[0].selector == "green_bolt"

    def test_valid_stop(self):
        cmd = validate_command_payload({
            "raw_text": "멈춰",
            "action": "stop",
            "command_id": "cmd_x",
            "targets": [],
            "exclude": [],
            "keep": [],
            "destinations": None,
            "primary_criteria": None,
        })
        assert cmd is not None
        assert cmd.action == "stop"

    def test_missing_action_rejected(self):
        # action is required by Command dataclass
        assert validate_command_payload({
            "raw_text": "anything",
            "targets": [],
        }) is None

    def test_completely_garbage(self):
        assert validate_command_payload({}) is None
        assert validate_command_payload({"foo": "bar"}) is None


# ---------------------------------------------------------------------------
# delete_audio
# ---------------------------------------------------------------------------

class TestDeleteAudio:
    def test_existing(self, tmp_path):
        p = tmp_path / "x.wav"
        p.write_bytes(b"x")
        assert delete_audio(str(p)) is True
        assert not p.exists()

    def test_missing_returns_false(self, tmp_path):
        # Does not raise, returns False
        assert delete_audio(str(tmp_path / "nope.wav")) is False
