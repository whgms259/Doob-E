#!/usr/bin/env python3
"""WebBridgeNode — DooB-E HTTP/UI gateway.

Replaces the HTTP/APP_STATE/MJPEG/TTS/dialog responsibilities of the old
``robot_web/server.py`` monolith. Subscribes to every system topic and
mirrors them into a single ``AppState`` dict exposed at ``/api/status``.
Subscribes to RealSense color/depth/camera_info for its own MJPEG stream
(separate from vision_node's YOLO inference subscription).

Behaviour preserved verbatim from server.py:
  - APP_STATE shape (vision/command/robot/voice sections)
  - dialog state machine — refresh_robot_target re-derived in dialog.py
    using imported target_selector matching helpers
  - PENDING_SORT shortage handling (now lives in target_selector_node)
  - MJPEG color stream (no overlays) + depth stream (with detection overlays)
  - depth heartbeat tracking (LAST_DEPTH_FRAME)
  - robot heartbeat tracking via /joint_states subscription
  - manual command injection POST /api/command → publishes /system/command

What this node does NOT do (now lives elsewhere):
  - YOLO inference → vision_node
  - Target selection / sort_task building → target_selector_node
  - Wake word detection → wake_word_node
  - STT → stt_node

Configuration (env vars, all optional — same names as server.py):
  ROBOT_WEB_PORT                    HTTP port (default 8000)
  ROBOT_STREAM_FPS                  MJPEG throttle
  ROBOT_COLOR_TOPIC, ROBOT_DEPTH_TOPIC, ROBOT_CAMERA_INFO_TOPIC
  ROBOT_HEARTBEAT_TOPIC             /joint_states by default
  ROBOT_HEARTBEAT_TIMEOUT_SEC       (default 2.0)
  ROBOT_DEPTH_HEARTBEAT_TIMEOUT_SEC (default 2.0)
  ROBOT_TTS_*                       TTS settings (see tts.py)
"""
from __future__ import annotations

import json
import os
import threading
import time
from http.server import ThreadingHTTPServer
from typing import Any, Dict, List, Optional

import rclpy
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String

from common.doobe_node import DoobENode

# Reuse target_selector helpers for dialog state derivation.
from target_selector_node.vision_history import VisionHistory
from vision_node.external_adapter import normalize_external_vision_payload

from .app_state import AppState
from .dialog import derive_dialog_state
from .frames import FrameStore
from .http_handler import make_handler_class
from .voice_state import make_voice_update


# ---------------------------------------------------------------------------
# Configuration — defaults match server.py
# ---------------------------------------------------------------------------

HOST = "0.0.0.0"
PORT = int(os.environ.get("ROBOT_WEB_PORT", "8000"))

COLOR_IMAGE_TOPIC = os.environ.get("ROBOT_COLOR_TOPIC", "/camera/camera/color/image_raw")
DEPTH_IMAGE_TOPIC = os.environ.get("ROBOT_DEPTH_TOPIC", "/camera/camera/aligned_depth_to_color/image_raw")
CAMERA_INFO_TOPIC = os.environ.get("ROBOT_CAMERA_INFO_TOPIC", "/camera/camera/color/camera_info")
# Doosan dsr_bringup2가 namespace=ROBOT_ID(default 'dsr01')로 joint_states publish하므로
# default를 namespace-match 형태로. ROBOT_HEARTBEAT_TOPIC env로 override 가능.
_ROBOT_ID = os.environ.get("ROBOT_ID", "dsr01")
ROBOT_HEARTBEAT_TOPIC = os.environ.get("ROBOT_HEARTBEAT_TOPIC", f"/{_ROBOT_ID}/joint_states")
ROBOT_HEARTBEAT_TIMEOUT_SEC = float(os.environ.get("ROBOT_HEARTBEAT_TIMEOUT_SEC", "2.0"))
DEPTH_HEARTBEAT_TIMEOUT_SEC = float(os.environ.get("ROBOT_DEPTH_HEARTBEAT_TIMEOUT_SEC", "2.0"))

# Detection-overlay colour map (server.py:96-103, 56-62 verbatim)
DETECTION_COLOR_BGR = {
    "red":    (0, 0, 255),
    "blue":   (255, 100, 0),
    "green":  (0, 255, 0),
    "yellow": (0, 255, 255),
}
YOLO_CLASS_COLORS = {
    "red bolt":    (0, 0, 255),
    "blue bolt":   (255, 100, 0),
    "green bolt":  (0, 255, 0),
    "yellow bolt": (0, 255, 255),
}


def _now_iso() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------

class WebBridgeNode(DoobENode):
    def __init__(self) -> None:
        super().__init__("web_bridge_node")

        # ---- in-memory state ----
        self.app_state = AppState()
        self.frames = FrameStore()
        self.vision_history = VisionHistory()  # used by dialog state machine
        # 명령 시점 baseline + recent history union으로 카메라 occlusion 시 모달 재발생 차단.
        self.sort_baseline_snapshots: List[Dict[str, Any]] = []
        self.last_baseline_command_id: Optional[str] = None
        # 한 번 sort_requested(=충분) 판정된 command_id는 그 이후 sort_pending_items로
        # 다시 가지 않음 — 진행 중 카메라 occlusion으로 모달이 다시 뜨는 현상 차단.
        self.cleared_command_id: Optional[str] = None

        # ---- ROS topic I/O ----
        # Listen everywhere. Mirror into APP_STATE; refresh dialog state when relevant.
        self.create_json_subscription("/system/command", self._on_command)
        self.create_json_subscription("/vision/detected_objects", self._on_vision)
        self.create_json_subscription("/robot/status", self._on_robot)
        self.create_json_subscription("/voice/wake_word", self._on_voice)
        self.create_subscription(JointState, ROBOT_HEARTBEAT_TOPIC, self._on_robot_heartbeat, 10)

        # Manual /api/command injection republishes here for target_selector to consume
        self.command_pub = self.create_json_publisher("/system/command")

        # 마이크 락 — wake_word_node 구독. manual(UI 토글) || auto(robot 동작 중) → locked.
        self.mic_lock_pub = self.create_json_publisher("/system/mic_locked")
        self.mic_muted_manual: bool = os.environ.get(
            "ROBOT_MIC_MUTED_ON_START", "0"
        ).lower() in {"1", "true", "yes", "on"}
        self.mic_muted_auto: bool = False
        self._publish_mic_lock()

        # ---- camera frames + MJPEG (RealSense) ----
        self.bridge = None
        self.color_frame_np = None
        self.depth_frame_np = None
        self.intrinsics: Optional[Dict[str, float]] = None
        try:
            from cv_bridge import CvBridge
            self.bridge = CvBridge()
        except ImportError as exc:
            self.get_logger().warning(f"cv_bridge unavailable ({exc}); camera streams disabled")

        if self.bridge is not None:
            self.create_subscription(Image, COLOR_IMAGE_TOPIC, self._on_color_image, 10)
            self.create_subscription(Image, DEPTH_IMAGE_TOPIC, self._on_depth_image, 10)
            self.create_subscription(CameraInfo, CAMERA_INFO_TOPIC, self._on_camera_info, 10)
            self.get_logger().info(
                f"camera subscriptions live: color={COLOR_IMAGE_TOPIC} depth={DEPTH_IMAGE_TOPIC}"
            )

        # ---- HTTP server (started in start_http_server) ----
        self._http_thread: Optional[threading.Thread] = None
        self._http_server: Optional[ThreadingHTTPServer] = None

        self.get_logger().info(
            f"web_bridge_node ready — port={PORT} stream_fps={os.environ.get('ROBOT_STREAM_FPS','15')} "
            f"heartbeat_topic={ROBOT_HEARTBEAT_TOPIC}"
        )

    # ====================================================================
    # ROS subscription callbacks
    # ====================================================================

    def _on_command(self, payload: Dict[str, Any]) -> None:
        # Inject manual command_id if missing (server.py:1135-1142 behaviour)
        if not payload.get("command_id"):
            payload = {**payload, "command_id": f"manual_{int(time.time() * 1000)}"}
        self.app_state.update("command", payload)

        action = payload.get("action")
        command_id = payload.get("command_id")

        if action == "stop":
            self.sort_baseline_snapshots = []
            self.last_baseline_command_id = None
            self.cleared_command_id = None
            return

        if action in ("sort", "deliver") and command_id != self.last_baseline_command_id:
            recent = self.vision_history.recent()
            current = self.app_state.read_section("vision")
            self.sort_baseline_snapshots = recent or ([current] if current else [])
            self.last_baseline_command_id = command_id
            self.cleared_command_id = None

        self._refresh_dialog_state()

    def _on_vision(self, payload: Dict[str, Any]) -> None:
        # Apply external-publisher field back-fill if needed (no-op when fields already present)
        normalized = normalize_external_vision_payload(payload)
        self.app_state.update("vision", normalized)
        # Buffer for stable_sort_vision (used by dialog derivation when sort command arrives)
        self.vision_history.remember(normalized)
        self._refresh_dialog_state()

    def _on_robot(self, payload: Dict[str, Any]) -> None:
        # Robot status from action/sort overwrites the dialog-derived state once
        # physical motion begins. This is the desired behaviour from server.py.
        self.app_state.update("robot", payload)
        # 자동 마이크 락: state ∈ {moving, picking, placing, error}일 때 락. idle / 미응답은 unlock.
        state = payload.get("state")
        new_auto = state in {"moving", "picking", "placing", "error"}
        if new_auto != self.mic_muted_auto:
            self.mic_muted_auto = new_auto
            self._publish_mic_lock()

    def _publish_mic_lock(self) -> None:
        locked = self.mic_muted_manual or self.mic_muted_auto
        payload = {
            "topic": "/system/mic_locked",
            "locked": locked,
            "manual": self.mic_muted_manual,
            "auto": self.mic_muted_auto,
        }
        self.publish_json(self.mic_lock_pub, payload)
        self.app_state.update("mic", payload)

    def _set_mic_lock(self, body: Dict[str, Any]) -> bool:
        """HTTP /api/mic 콜백 — manual 락만 변경. 합산 결과(locked) 반환."""
        if body.get("toggle"):
            self.mic_muted_manual = not self.mic_muted_manual
        elif "muted" in body:
            self.mic_muted_manual = bool(body.get("muted"))
        self.get_logger().info(
            f"mic manual={'MUTED' if self.mic_muted_manual else 'UNMUTED'} (UI 요청)"
        )
        self._publish_mic_lock()
        return self.mic_muted_manual or self.mic_muted_auto

    def _on_voice(self, payload: Dict[str, Any]) -> None:
        current = self.app_state.read_section("voice")
        merged = make_voice_update(
            state=str(payload.get("state") or "detected"),
            current=current,
            wake_word=payload.get("wake_word") or current.get("wake_word") or "두비야",
            confidence=payload.get("confidence"),
        )
        # Preserve any extra payload fields (e.g. audio_path from /voice/wake_word event)
        for k, v in payload.items():
            merged.setdefault(k, v)
        self.app_state.update("voice", merged)

    def _on_robot_heartbeat(self, _msg: JointState) -> None:
        self.app_state.mark_robot_heartbeat()

    # ====================================================================
    # Camera frames — encode JPEGs for MJPEG, mirror to FrameStore
    # ====================================================================

    def _on_camera_info(self, msg: CameraInfo) -> None:
        self.intrinsics = {
            "fx": msg.k[0], "fy": msg.k[4],
            "ppx": msg.k[2], "ppy": msg.k[5],
        }

    def _on_color_image(self, msg: Image) -> None:
        if self.bridge is None:
            return
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            self.color_frame_np = image
            jpeg = self._encode_jpeg(image)
            if jpeg:
                self.frames.update("color", jpeg)
        except Exception as exc:                   # noqa: BLE001
            self.get_logger().warning(f"color image conversion failed: {exc}")

    def _on_depth_image(self, msg: Image) -> None:
        self.app_state.mark_depth_frame()
        if self.bridge is None:
            return
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            self.depth_frame_np = depth
            colorized = self._colorize_depth(depth)
            self._draw_detections(colorized)
            jpeg = self._encode_jpeg(colorized)
            if jpeg:
                self.frames.update("depth", jpeg)
        except Exception as exc:                   # noqa: BLE001
            self.get_logger().warning(f"depth image conversion failed: {exc}")

    def _encode_jpeg(self, image) -> Optional[bytes]:
        import cv2                                 # imported lazily — only when frames flow
        ok, buf = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
        return buf.tobytes() if ok else None

    def _colorize_depth(self, depth):
        import cv2
        import numpy as np
        depth = np.nan_to_num(depth, nan=0.0, posinf=0.0, neginf=0.0)
        if depth.dtype != np.uint8:
            depth = cv2.normalize(depth, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
        return cv2.applyColorMap(depth, cv2.COLORMAP_TURBO)

    def _draw_detections(self, image) -> None:
        """Overlay bbox labels onto the depth-colorized image (server.py:1920-1943 verbatim)."""
        import cv2
        vision = self.app_state.read_section("vision")
        source_w = vision.get("image_width") or image.shape[1]
        source_h = vision.get("image_height") or image.shape[0]
        scale_x = image.shape[1] / max(source_w, 1)
        scale_y = image.shape[0] / max(source_h, 1)
        for obj in vision.get("objects", []):
            bbox = obj.get("bbox") or {}
            if not bbox:
                continue
            x1 = int((bbox.get("x_min") or bbox.get("x1") or bbox.get("left") or 0) * scale_x)
            y1 = int((bbox.get("y_min") or bbox.get("y1") or bbox.get("top") or 0) * scale_y)
            x2 = int((bbox.get("x_max") or bbox.get("x2")
                      or (bbox.get("x", 0) + bbox.get("width", 0))) * scale_x)
            y2 = int((bbox.get("y_max") or bbox.get("y2")
                      or (bbox.get("y", 0) + bbox.get("height", 0))) * scale_y)
            label = obj.get("name") or obj.get("category") or "object"
            conf = obj.get("confidence")
            if conf is not None:
                label = f"{label} {float(conf):.2f}"
            color = (
                YOLO_CLASS_COLORS.get(obj.get("class_name"))
                or YOLO_CLASS_COLORS.get(obj.get("name"))
                or DETECTION_COLOR_BGR.get(obj.get("color"))
                or (0, 255, 0)
            )
            cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
            cv2.putText(image, label, (x1, max(18, y1 - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

    # ====================================================================
    # Dialog state derivation (refresh_robot_target equivalent)
    # ====================================================================

    def _refresh_dialog_state(self) -> None:
        """Recompute dialog state from current command + vision and merge into APP_STATE.robot."""
        command = self.app_state.read_section("command")
        vision = self.app_state.read_section("vision")
        if not command or not command.get("command_id"):
            return
        cmd_id = command.get("command_id")
        # 충분 판정된 명령은 이후 dialog evaluation 자체 skip — keep_result 계산 + 모달 연결
        # 모두 끊김. 이후 robot.state는 motion이 publish하는 값으로만 갱신.
        if self.cleared_command_id == cmd_id:
            return
        snapshots = list(self.sort_baseline_snapshots) + self.vision_history.recent()
        update = derive_dialog_state(command, vision, snapshots=snapshots)
        if not update:
            return
        if update.get("state") == "sort_requested":
            self.cleared_command_id = cmd_id
        self.app_state.patch_robot(update)

    # ====================================================================
    # HTTP server lifecycle
    # ====================================================================

    def _connection_state(self) -> Dict[str, Any]:
        return self.app_state.connection_state(
            robot_timeout_sec=ROBOT_HEARTBEAT_TIMEOUT_SEC,
            depth_timeout_sec=DEPTH_HEARTBEAT_TIMEOUT_SEC,
            heartbeat_topic=ROBOT_HEARTBEAT_TOPIC,
        )

    def _inject_command(self, payload: Dict[str, Any]) -> None:
        """POST /api/command — re-publish on /system/command for target_selector."""
        if not payload.get("command_id"):
            payload = {**payload, "command_id": f"manual_{int(time.time() * 1000)}"}
        self.publish_json(self.command_pub, payload)
        self.get_logger().info(
            f"manual command injected: action={payload.get('action')} command_id={payload.get('command_id')}"
        )

    def start_http_server(self) -> None:
        # Prefer the colcon-installed share/<pkg>/static; fall back to source-relative path.
        share_static = os.environ.get(
            "WEB_BRIDGE_STATIC_DIR",
            os.path.join(os.path.dirname(__file__), "static"),
        )
        if not os.path.isdir(share_static):
            share_static = os.path.join(os.path.dirname(__file__), "static")

        handler_cls = make_handler_class(
            app_state=self.app_state,
            frames=self.frames,
            static_dir=share_static,
            inject_command=self._inject_command,
            connection_state=self._connection_state,
            set_mic_lock=self._set_mic_lock,
        )
        self._http_server = ThreadingHTTPServer((HOST, PORT), handler_cls)
        self._http_thread = threading.Thread(
            target=self._http_server.serve_forever,
            daemon=True,
            name="web_bridge_http",
        )
        self._http_thread.start()
        self.get_logger().info(
            f"HTTP server live — http://127.0.0.1:{PORT}/ static_dir={share_static}"
        )

    def shutdown_http(self) -> None:
        if self._http_server is not None:
            self._http_server.shutdown()
            self._http_server.server_close()
            self._http_server = None


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None) -> None:
    rclpy.init(args=args)
    node = WebBridgeNode()
    node.start_http_server()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_http()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
