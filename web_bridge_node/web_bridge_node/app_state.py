"""AppState — thread-safe wrapper around the previously-global APP_STATE dict.

Verbatim default schema from ``robot_web/server.py:142-179``. The class
encapsulates the lock so callers don't have to remember to acquire it, and
provides a deep-copy ``read()`` so HTTP handlers can serialize the dict
without holding the lock during JSON encoding.
"""
from __future__ import annotations

import copy
import threading
import time
from typing import Any, Dict, Optional


# Default empty payload — same shape as server.py's APP_STATE
def _default_state() -> Dict[str, Any]:
    return {
        "vision": {
            "topic": "/vision/detected_objects",
            "timestamp": None,
            "total_count": 0,
            "objects": [],
        },
        "command": {
            "topic": "/system/command",
            "command_id": None,
            "raw_text": "",
            "action": None,
            "primary_criteria": None,
            "targets": [],
            "destinations": {},
        },
        "robot": {
            "topic": "/robot/status",
            "timestamp": None,
            "state": "idle",
            "current_target_id": None,
            "task_progress": {"current": 0, "total": 0},
            "message": "비전/명령 입력을 기다리는 중입니다.",
            "raw_text": "",
        },
        "voice": {
            "topic": "/voice/wake_word",
            "timestamp": None,
            "state": "idle",
            "event_id": 0,
            "wake_word": None,
            "confidence": None,
        },
    }


class AppState:
    """Thread-safe holder for the four-section state dict + heartbeat tracking."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._state: Dict[str, Any] = _default_state()
        self._last_robot_heartbeat: float = 0.0
        self._last_depth_frame: float = 0.0

    # ---- whole-section read/write ---------------------------------------

    def update(self, section: str, payload: Dict[str, Any]) -> None:
        """Replace the entire section. Caller is responsible for shape consistency."""
        with self._lock:
            self._state[section] = payload

    def read(self) -> Dict[str, Any]:
        """Return a deep-copy snapshot — safe to serialize outside the lock."""
        with self._lock:
            return copy.deepcopy(self._state)

    def read_section(self, section: str) -> Dict[str, Any]:
        with self._lock:
            return copy.deepcopy(self._state.get(section) or {})

    # ---- partial-update helper (used by dialog state derivation) --------

    def patch_robot(self, updates: Dict[str, Any]) -> None:
        """Merge ``updates`` into the robot section (does not replace whole section)."""
        with self._lock:
            self._state.setdefault("robot", {}).update(updates)

    def patch_voice(self, updates: Dict[str, Any]) -> None:
        with self._lock:
            self._state.setdefault("voice", {}).update(updates)

    # ---- heartbeats ------------------------------------------------------

    def mark_robot_heartbeat(self) -> None:
        self._last_robot_heartbeat = time.time()

    def mark_depth_frame(self) -> None:
        self._last_depth_frame = time.time()

    def connection_state(
        self,
        robot_timeout_sec: float,
        depth_timeout_sec: float,
        heartbeat_topic: str,
    ) -> Dict[str, Any]:
        """Server.py:1157-1167 verbatim — connection liveness summary."""
        now = time.time()
        robot_age: Optional[float] = (now - self._last_robot_heartbeat) if self._last_robot_heartbeat else None
        depth_age: Optional[float] = (now - self._last_depth_frame) if self._last_depth_frame else None
        return {
            "robot_connected": robot_age is not None and robot_age < robot_timeout_sec,
            "depth_camera_online": depth_age is not None and depth_age < depth_timeout_sec,
            "robot_heartbeat_age_sec": round(robot_age, 2) if robot_age is not None else None,
            "depth_frame_age_sec": round(depth_age, 2) if depth_age is not None else None,
            "robot_heartbeat_topic": heartbeat_topic,
        }
