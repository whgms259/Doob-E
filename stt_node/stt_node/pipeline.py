"""Pure helpers for stt_node — testable in isolation (no rclpy/openai dep)."""
from __future__ import annotations

import os
from pathlib import Path
from typing import Any, Dict, Optional

from common.interfaces import Command, WakeWordEvent


def extract_audio_path(payload: Dict[str, Any]) -> Optional[str]:
    """Validate a /voice/wake_word payload and return its audio_path, or None.

    Returns None when the payload is malformed, has no audio_path, or
    audio_path is not a non-empty string. Callers should treat None as
    "skip this event silently".
    """
    try:
        event = WakeWordEvent.from_dict(payload)
    except (KeyError, ValueError, TypeError):
        return None
    path = event.audio_path
    if not path or not isinstance(path, str) or not path.strip():
        return None
    return path


def is_audio_file_readable(path: str) -> bool:
    """Cheap pre-flight check before sending the file to OpenAI."""
    p = Path(path)
    return p.is_file() and p.stat().st_size > 0


def validate_command_payload(payload: Dict[str, Any]) -> Optional[Command]:
    """Validate a parser output dict against the Command dataclass.

    Returns the Command on success, None if the payload doesn't conform to
    INTERFACES.md §2 (so callers can drop it instead of publishing garbage).
    """
    try:
        return Command.from_dict(payload)
    except (KeyError, ValueError, TypeError):
        return None


def delete_audio(path: str) -> bool:
    """Best-effort wav deletion. Returns True if deleted, False otherwise."""
    try:
        os.unlink(path)
        return True
    except OSError:
        return False
