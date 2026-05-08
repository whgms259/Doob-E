"""Voice pipeline state helper.

Verbatim from ``robot_web/server.py:1308`` family. Used by web_bridge to
mirror voice section updates that originate either from /voice/wake_word
events or from internal STT pipeline progress markers (recording /
transcribing / parsing / command_ready).
"""
from __future__ import annotations

import time
from typing import Any, Dict


def now_iso() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def make_voice_update(state: str, current: Dict[str, Any], **extra: Any) -> Dict[str, Any]:
    """Build a voice-section partial dict.

    ``state`` is the pipeline phase (idle / recording / transcribing /
    parsing / command_ready / heard / detected / error). ``current`` is the
    existing voice dict (used to bump ``event_id`` on detection events).
    """
    payload: Dict[str, Any] = {
        "topic": "/voice/wake_word",
        "timestamp": now_iso(),
        "state": state,
        "event_id": int(current.get("event_id") or 0),
        "wake_word": current.get("wake_word") or "두비야",
    }
    if state == "detected":
        # Bump event_id every detection so UI can deduplicate / animate.
        payload["event_id"] = int(current.get("event_id") or 0) + 1
    payload.update(extra)
    return payload
