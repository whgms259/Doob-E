"""Unit tests for wake_word_node helper functions.

Heavy parts (WakeupWord, sounddevice, rclpy) are not exercised here — those
need integration testing on the robot. We test the cheap, deterministic bits:
audio path generation and stale wav cleanup.
"""
import os
import sys
import time
from pathlib import Path

import pytest

# Make ``wake_word_node.audio_files`` importable without installing the
# package. We test only the pure helpers — the Node class needs rclpy and is
# integration-tested separately.
PACKAGE_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE_ROOT))

from wake_word_node.audio_files import (   # noqa: E402
    AUDIO_PREFIX,
    cleanup_stale_audio,
    make_audio_path,
    write_wav,
)


class TestMakeAudioPath:
    def test_starts_with_prefix(self):
        path = make_audio_path()
        assert path.name.startswith(AUDIO_PREFIX)
        assert path.suffix == ".wav"

    def test_under_target_directory(self, tmp_path):
        path = make_audio_path(directory=tmp_path)
        assert path.parent == tmp_path

    def test_unique_per_call(self, tmp_path):
        paths = {make_audio_path(directory=tmp_path) for _ in range(20)}
        # 8-hex token gives 4 billion possibilities; 20 calls collisionless
        assert len(paths) == 20


class TestCleanupStaleAudio:
    def test_removes_old_files(self, tmp_path):
        old = tmp_path / f"{AUDIO_PREFIX}old.wav"
        old.write_bytes(b"x")
        # Backdate 2 hours
        backdate = time.time() - 7200
        os.utime(old, (backdate, backdate))

        new = tmp_path / f"{AUDIO_PREFIX}new.wav"
        new.write_bytes(b"y")

        removed = cleanup_stale_audio(directory=tmp_path, max_age_sec=3600)
        assert removed == 1
        assert not old.exists()
        assert new.exists()

    def test_ignores_non_doobe_wav_files(self, tmp_path):
        unrelated = tmp_path / "other.wav"
        unrelated.write_bytes(b"x")
        backdate = time.time() - 7200
        os.utime(unrelated, (backdate, backdate))

        removed = cleanup_stale_audio(directory=tmp_path, max_age_sec=3600)
        assert removed == 0
        assert unrelated.exists()

    def test_handles_missing_directory(self, tmp_path):
        missing = tmp_path / "does_not_exist"
        # Should not raise
        assert cleanup_stale_audio(directory=missing) == 0

    def test_no_files_returns_zero(self, tmp_path):
        assert cleanup_stale_audio(directory=tmp_path) == 0


class TestWriteWav:
    def test_writes_valid_pcm_s16(self, tmp_path):
        import wave

        import numpy as np

        audio = np.zeros(16000, dtype=np.int16)
        path = tmp_path / "test.wav"
        write_wav(path, audio, sample_rate=16000)

        assert path.exists()
        with wave.open(str(path), "rb") as wf:
            assert wf.getnchannels() == 1
            assert wf.getsampwidth() == 2
            assert wf.getframerate() == 16000
            assert wf.getnframes() == 16000
