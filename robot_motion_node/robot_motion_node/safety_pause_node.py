"""Safety pause sidecar for Doosan motion.

This node keeps emergency-style demo pause/resume outside the main motion node.
It subscribes to ``/robot/safety`` and calls Doosan's controller services:

- ``/<ROBOT_ID>/motion/move_pause`` when a hand is detected
- ``/<ROBOT_ID>/motion/move_resume`` when the hand disappears
"""
from __future__ import annotations

import os
import time
from typing import Any, Dict, Optional

import rclpy
from dsr_msgs2.srv import MovePause, MoveResume

from common.doobe_node import DoobENode


ROBOT_ID = os.environ.get("ROBOT_ID", "dsr01")
DEBOUNCE_SEC = float(os.environ.get("ROBOT_SAFETY_PAUSE_DEBOUNCE_SEC", "0.3"))
CLEAR_HOLD_SEC = float(os.environ.get("ROBOT_SAFETY_CLEAR_HOLD_SEC", "1.0"))


class SafetyPauseNode(DoobENode):
    """Bridge HAND safety events to Doosan motion pause/resume services."""

    def __init__(self) -> None:
        super().__init__("safety_pause_node")

        self.pause_service_name = os.environ.get(
            "ROBOT_MOVE_PAUSE_SERVICE",
            f"/{ROBOT_ID}/motion/move_pause",
        )
        self.resume_service_name = os.environ.get(
            "ROBOT_MOVE_RESUME_SERVICE",
            f"/{ROBOT_ID}/motion/move_resume",
        )

        self.pause_client = self.create_client(MovePause, self.pause_service_name)
        self.resume_client = self.create_client(MoveResume, self.resume_service_name)

        self.motion_paused = False
        self.desired_paused = False
        self.pending_action: Optional[str] = None
        self.pending_pause_source = "pending_hand"
        self.pending_resume_source = "pending_clear"
        self.last_transition_at = 0.0
        self.last_hand_state: Optional[bool] = None
        self.clear_started_at: Optional[float] = None
        self.clear_source = "pending_clear"

        self.create_json_subscription("/robot/safety", self._on_safety)
        self.create_json_subscription("/system/safety_resume", self._on_safety_resume)
        self.create_timer(0.1, self._process_clear_hold)
        self.create_timer(2.0, self._log_service_readiness)

        self.get_logger().info(
            "safety_pause_node ready: "
            f"pause={self.pause_service_name}, resume={self.resume_service_name}, "
            f"debounce={DEBOUNCE_SEC:.1f}s, clear_hold={CLEAR_HOLD_SEC:.1f}s"
        )

    def _log_service_readiness(self) -> None:
        pause_ready = self.pause_client.wait_for_service(timeout_sec=0.0)
        resume_ready = self.resume_client.wait_for_service(timeout_sec=0.0)
        if pause_ready and resume_ready:
            return
        self.get_logger().warn(
            "waiting for Doosan pause/resume services: "
            f"pause_ready={pause_ready}, resume_ready={resume_ready}"
        )

    def _on_safety(self, payload: Dict[str, Any]) -> None:
        hand_detected = bool(payload.get("hand_detected", False))
        source = str(payload.get("source") or "unknown")

        if hand_detected == self.last_hand_state:
            if not hand_detected and self.motion_paused:
                self._schedule_resume(source)
            return

        self.last_hand_state = hand_detected
        self.desired_paused = hand_detected

        if hand_detected:
            self.clear_started_at = None
            if not self._transition_allowed():
                self.get_logger().info("pause transition ignored by debounce")
                return
            self._request_pause(source)
            return

        self._schedule_resume(source)

    def _on_safety_resume(self, payload: Dict[str, Any]) -> None:
        source = str(payload.get("source") or "manual")
        self.clear_started_at = None
        self._request_resume(source)

    def _schedule_resume(self, source: str) -> None:
        self.desired_paused = False
        self.pending_resume_source = source
        self.clear_source = source
        if CLEAR_HOLD_SEC <= 0.0:
            self._request_resume(source)
            return
        if self.clear_started_at is None:
            self.clear_started_at = time.monotonic()
            self.get_logger().warn(
                f"HAND cleared from {source} — waiting {CLEAR_HOLD_SEC:.1f}s before resume"
            )

    def _process_clear_hold(self) -> None:
        if self.clear_started_at is None:
            return
        if time.monotonic() - self.clear_started_at < CLEAR_HOLD_SEC:
            return
        source = self.clear_source
        self.clear_started_at = None
        self._request_resume(source)

    def _transition_allowed(self) -> bool:
        now = time.monotonic()
        if now - self.last_transition_at < DEBOUNCE_SEC:
            return False
        self.last_transition_at = now
        return True

    def _request_pause(self, source: str) -> None:
        self.desired_paused = True
        self.clear_started_at = None
        self.pending_pause_source = source
        if self.motion_paused or self.pending_action == "pause":
            return
        if self.pending_action == "resume":
            self.get_logger().warn("pause requested while resume is pending — will pause after resume response")
            return
        if not self.pause_client.wait_for_service(timeout_sec=0.0):
            self.get_logger().error(f"pause service unavailable: {self.pause_service_name}")
            return

        self.pending_action = "pause"
        self.get_logger().warn(f"HAND detected from {source} — requesting motion pause")
        future = self.pause_client.call_async(MovePause.Request())
        future.add_done_callback(lambda done: self._handle_pause_response(done))

    def _request_resume(self, source: str) -> None:
        self.desired_paused = False
        self.pending_resume_source = source
        if not self.motion_paused and self.pending_action != "pause":
            return
        if self.pending_action == "pause":
            return
        if self.pending_action == "resume":
            return
        if not self.resume_client.wait_for_service(timeout_sec=0.0):
            self.get_logger().error(f"resume service unavailable: {self.resume_service_name}")
            return

        self.pending_action = "resume"
        self.get_logger().warn(f"HAND cleared from {source} — requesting motion resume")
        future = self.resume_client.call_async(MoveResume.Request())
        future.add_done_callback(lambda done: self._handle_resume_response(done))

    def _handle_pause_response(self, future: Any) -> None:
        self.pending_action = None
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"move_pause service failed: {exc}")
            return

        if bool(response.success):
            self.motion_paused = True
            self.get_logger().warn("motion pause confirmed")
            if not self.desired_paused:
                self._request_resume(self.pending_resume_source)
            return
        self.motion_paused = False
        if self.desired_paused:
            self.get_logger().error("move_pause returned success=false")
            return
        self.get_logger().warn("move_pause returned success=false after HAND already cleared")

    def _handle_resume_response(self, future: Any) -> None:
        self.pending_action = None
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"move_resume service failed: {exc}")
            return

        if response.success:
            self.motion_paused = False
            self.get_logger().warn("motion resume confirmed")
            if self.desired_paused:
                self._request_pause(self.pending_pause_source)
            return
        if self.desired_paused:
            self.get_logger().warn("move_resume returned success=false while HAND is present — requesting pause")
            self._request_pause(self.pending_pause_source)
            return
        self.motion_paused = False
        self.get_logger().error("move_resume returned success=false")


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = SafetyPauseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
