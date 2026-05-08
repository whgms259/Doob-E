"""TelemetryNode — passive recorder of doobE runtime events to PostgreSQL.

Subscribes:
- /system/command       (voice command + GPT-4o parsed intent)
- /robot/status         (high-level robot lifecycle from doobE action nodes)
- /dsr01/msg/robot_state (Doosan blackbox: joints + TCP + safety flags @ 100Hz)

Each payload is handed to a background DBWriter (bounded queue + worker
thread + batched inserts). The realtime ROS path stays non-blocking even
when the database is slow or unreachable.

Why a separate node?
- Centralises persistence so the realtime ROS path (vision/voice/motion) never
  touches a DB connection.
- Survives DB outages without affecting robot control.

Doosan robot_state quirk: published at ~100Hz. We downsample to 1Hz before
INSERT so PostgreSQL doesn't drown — see ROBOT_STATE_MIN_INTERVAL_S.
"""
from __future__ import annotations

import os
import time
from typing import Any, Dict, List, Optional

import rclpy

from common.doobe_node import DoobENode

from .db_writer import DBWriter


SYSTEM_COMMAND_TOPIC = "/system/command"
ROBOT_STATUS_TOPIC = "/robot/status"
ROBOT_STATE_TOPIC = "/dsr01/msg/robot_state"
ROBOT_STATE_MIN_INTERVAL_S = 1.0
DEFAULT_DSN = "postgresql://doobe:doobe_dev@127.0.0.1:5432/doobe"


def _first(seq: Optional[List[Any]]) -> Optional[Any]:
    return seq[0] if seq else None


def _to_list(value: Any) -> List[float]:
    """Convert ROS array fields (tuple, array.array, list) to plain list[float]."""
    if value is None:
        return []
    return [float(v) for v in value]


class TelemetryNode(DoobENode):
    def __init__(self) -> None:
        super().__init__("telemetry_node")
        dsn = os.environ.get("DOOBE_DB_URL", DEFAULT_DSN)
        self._writer = DBWriter(dsn)
        self._writer.start()
        self._last_robot_state_time = 0.0

        self.create_json_subscription(SYSTEM_COMMAND_TOPIC, self._on_system_command)
        self.create_json_subscription(ROBOT_STATUS_TOPIC, self._on_robot_status)
        self._subscribe_robot_state()

        self.get_logger().info(
            "telemetry_node alive — subscribed to "
            f"{SYSTEM_COMMAND_TOPIC}, {ROBOT_STATUS_TOPIC}, "
            f"{ROBOT_STATE_TOPIC} (downsampled to "
            f"{1.0 / ROBOT_STATE_MIN_INTERVAL_S:.0f}Hz); writing to {dsn}"
        )

    # ---- robot_state (Doosan blackbox) ----------------------------------

    def _subscribe_robot_state(self) -> None:
        """Subscribe to /dsr01/msg/robot_state if dsr_msgs2 is available.

        We import lazily so this node still loads on machines without the
        Doosan packages (e.g. CI / pure-software dev shells).
        """
        try:
            from dsr_msgs2.msg import RobotState
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(
                f"dsr_msgs2 unavailable ({exc}); robot blackbox disabled"
            )
            return

        self.create_subscription(RobotState, ROBOT_STATE_TOPIC, self._on_robot_state, 10)

    # Doosan robot_state enum values that mean "robot is stopped for safety":
    # 5=SAFE_STOP, 6/7=EMERGENCY_STOP, 10=SAFE_STOP2, 11=SAFE_OFF2
    SAFETY_STOP_STATES = frozenset({5, 6, 7, 10, 11})

    def _on_robot_state(self, msg: Any) -> None:
        now = time.monotonic()
        if now - self._last_robot_state_time < ROBOT_STATE_MIN_INTERVAL_S:
            return
        self._last_robot_state_time = now

        state = int(getattr(msg, "robot_state", 0))
        row = {
            "joint_pos_deg": _to_list(getattr(msg, "current_posj", None)),
            "joint_vel": _to_list(getattr(msg, "current_velj", None)),
            "joint_torque": _to_list(getattr(msg, "actual_jts", None)),
            "joint_current": _to_list(getattr(msg, "actual_mc", None)),
            "joint_temp": _to_list(getattr(msg, "actual_mt", None)),
            "tcp_pos": _to_list(getattr(msg, "current_posx", None)),
            "tcp_vel": _to_list(getattr(msg, "current_velx", None)),
            "robot_state": state,
            "is_estop": state in self.SAFETY_STOP_STATES,
            "raw_msg": {
                "robot_state_str": str(getattr(msg, "robot_state_str", "")),
                "actual_mode": int(getattr(msg, "actual_mode", 0)),
                "actual_space": int(getattr(msg, "actual_space", 0)),
            },
        }
        self._writer.put("robot_telemetry", row)

    def _on_system_command(self, payload: Dict[str, Any]) -> None:
        targets = payload.get("targets") or []
        row = {
            "trace_id": payload.get("command_id") or "unknown",
            "source_node": payload.get("source_node") or "stt_node",
            "topic": SYSTEM_COMMAND_TOPIC,
            "audio_path": payload.get("audio_path"),
            "transcript": payload.get("raw_text"),
            "intent": payload.get("action"),
            "target_label": _first(targets),
            "latency_ms": payload.get("latency_ms"),
            "success": None,
            "error_code": None,
            "raw_msg": payload,
        }
        self._writer.put("interaction_events", row)

    def _on_robot_status(self, payload: Dict[str, Any]) -> None:
        row = {
            "trace_id": payload.get("trace_id") or payload.get("command_id"),
            "status": payload.get("state") or "unknown",
            "phase": payload.get("phase"),
            "current_task_id": None,
            "payload": payload,
        }
        self._writer.put("robot_status_events", row)

    def destroy_node(self) -> bool:
        self._writer.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TelemetryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
