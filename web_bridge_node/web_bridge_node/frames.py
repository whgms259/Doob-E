"""FrameStore — thread-safe holder for the most recent JPEG-encoded camera frames.

Verbatim from ``robot_web/server.py:142-145, 1201-1209``. Each kind ("color"
/ "depth") holds the latest JPEG bytes; MJPEG handler reads on each tick.
"""
from __future__ import annotations

import threading
from typing import Dict, Optional


class FrameStore:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._frames: Dict[str, Optional[bytes]] = {"color": None, "depth": None}

    def update(self, kind: str, jpeg_bytes: bytes) -> None:
        with self._lock:
            self._frames[kind] = jpeg_bytes

    def read(self, kind: str) -> Optional[bytes]:
        with self._lock:
            return self._frames.get(kind)
