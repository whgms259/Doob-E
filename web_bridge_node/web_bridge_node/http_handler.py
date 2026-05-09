"""HTTP request handler — verbatim behaviour from ``robot_web/server.py:1487-1565``.

The handler is built via a factory so it can close over the ``AppState``,
``FrameStore``, command-injection callback, and connection-state callback
provided by the host node — avoiding the global-singleton pattern of
``server.py`` while preserving every endpoint and response shape.

Endpoints:
  GET  /                       → static index.html (and other static files)
  GET  /api/status             → APP_STATE + connection summary (JSON)
  GET  /api/camera/color.mjpg  → MJPEG stream (multipart/x-mixed-replace)
  GET  /api/camera/depth.mjpg  → MJPEG stream
  POST /api/tts                → mp3 bytes (synthesize_speech)
  POST /api/command            → manually inject /system/command (testing)
"""
from __future__ import annotations

import json
import os
import time
from http.server import SimpleHTTPRequestHandler
from typing import Any, Callable, Dict

from .app_state import AppState
from .frames import FrameStore
from .tts import synthesize_speech


# Streaming throttle — server.py uses ROBOT_STREAM_FPS env (default 15)
STREAM_FPS = float(os.environ.get("ROBOT_STREAM_FPS", "15"))


def make_handler_class(
    *,
    app_state: AppState,
    frames: FrameStore,
    static_dir: str,
    inject_command: Callable[[Dict[str, Any]], None],
    connection_state: Callable[[], Dict[str, Any]],
    set_mic_lock: Callable[[Dict[str, Any]], bool],
):
    """Return a ``BaseHTTPRequestHandler`` subclass with closures over our state.

    ``inject_command`` is called with a parsed dict when ``POST /api/command``
    arrives — typically the host node will validate via Command dataclass and
    publish to ``/system/command``.
    """

    class RobotWebHandler(SimpleHTTPRequestHandler):
        # ---- response helpers --------------------------------------------

        def send_json(self, payload: Dict[str, Any], status: int = 200) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def send_audio(self, audio: bytes, status: int = 200) -> None:
            self.send_response(status)
            self.send_header("Content-Type", "audio/mpeg")
            self.send_header("Content-Length", str(len(audio)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(audio)

        # ---- routing ------------------------------------------------------

        def translate_path(self, path):              # noqa: D401 — overriding stdlib
            """Serve static files from our static_dir, not cwd."""
            try:
                relative = path.lstrip("/").split("?", 1)[0].split("#", 1)[0]
                if not relative:
                    relative = "index.html"
                return os.path.join(static_dir, relative)
            except Exception:                       # noqa: BLE001
                return super().translate_path(path)

        def do_GET(self) -> None:
            if self.path == "/api/status":
                payload = app_state.read()
                payload["connection"] = connection_state()
                self.send_json(payload)
                return
            if self.path == "/api/camera/color.mjpg":
                self.stream_mjpeg("color")
                return
            if self.path == "/api/camera/depth.mjpg":
                self.stream_mjpeg("depth")
                return
            super().do_GET()

        def do_POST(self) -> None:
            if self.path == "/api/tts":
                length = int(self.headers.get("Content-Length", "0"))
                try:
                    payload = json.loads(self.rfile.read(length).decode("utf-8"))
                    audio = synthesize_speech(payload.get("text", ""))
                    self.send_audio(audio)
                except Exception as exc:            # noqa: BLE001
                    self.send_json({"ok": False, "error": str(exc)}, status=500)
                return

            if self.path == "/api/mic":
                length = int(self.headers.get("Content-Length", "0"))
                try:
                    body = json.loads(self.rfile.read(length).decode("utf-8")) if length else {}
                except json.JSONDecodeError:
                    body = {}
                locked = set_mic_lock(body)
                self.send_json({"ok": True, "mic_muted": locked})
                return

            if self.path != "/api/command":
                self.send_json({"error": "not_found"}, status=404)
                return

            length = int(self.headers.get("Content-Length", "0"))
            try:
                payload = json.loads(self.rfile.read(length).decode("utf-8"))
                inject_command(payload)
                self.send_json({"ok": True})
            except json.JSONDecodeError as exc:
                self.send_json({"ok": False, "error": str(exc)}, status=400)

        # ---- MJPEG streaming ---------------------------------------------

        def stream_mjpeg(self, kind: str) -> None:
            self.send_response(200)
            self.send_header("Age", "0")
            self.send_header("Cache-Control", "no-cache, private")
            self.send_header("Pragma", "no-cache")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()

            delay = 1.0 / max(STREAM_FPS, 1.0)
            while True:
                frame = frames.read(kind)
                if frame is None:
                    time.sleep(0.1)
                    continue
                try:
                    self.wfile.write(b"--frame\r\n")
                    self.wfile.write(b"Content-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii"))
                    self.wfile.write(frame)
                    self.wfile.write(b"\r\n")
                    time.sleep(delay)
                except (BrokenPipeError, ConnectionResetError):
                    break

        # ---- silence default access logging — ROS logger is enough -------

        def log_message(self, format, *args):       # noqa: A002,D401
            return

    return RobotWebHandler
