"""Audio file management for wake_word_node.

Pure functions only — no rclpy / sounddevice / openwakeword dependency, so
this module can be unit-tested in isolation.
"""
from __future__ import annotations

import secrets
import time
import wave
from pathlib import Path


AUDIO_PREFIX = "doobe_wake_"
AUDIO_DIR = Path("/tmp")
CLEANUP_AGE_SEC = 3600   # 1 hour, per INTERFACES.md §5


def make_audio_path(directory: Path = AUDIO_DIR) -> Path:
    """Return an unused absolute path for the next recording."""
    token = secrets.token_hex(4)
    return directory / f"{AUDIO_PREFIX}{token}.wav"


def cleanup_stale_audio(directory: Path = AUDIO_DIR, max_age_sec: float = CLEANUP_AGE_SEC) -> int:
    """Best-effort: delete ``doobe_wake_*.wav`` older than ``max_age_sec``.

    Returns the number of files removed. Errors are swallowed (best-effort
    cleanup must never block the node from starting).
    """
    if not directory.exists():
        return 0
    cutoff = time.time() - max_age_sec
    removed = 0
    for path in directory.glob(f"{AUDIO_PREFIX}*.wav"):
        try:
            if path.stat().st_mtime < cutoff:
                path.unlink()
                removed += 1
        except OSError:
            continue
    return removed


def write_wav(path: Path, audio, sample_rate: int) -> None:
    """Write 16-bit mono PCM samples to ``path``."""
    with wave.open(str(path), "wb") as wav_file:
        wav_file.setnchannels(1)
        wav_file.setsampwidth(2)         # int16
        wav_file.setframerate(sample_rate)
        wav_file.writeframes(audio.tobytes())
