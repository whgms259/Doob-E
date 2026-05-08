"""TelemetryNode — passive recorder of doobE runtime events to PostgreSQL.

Phase 1 step 3d: subscribes to /system/command and /robot/status, hands every
payload to a background DBWriter (bounded queue + worker thread + batched
inserts). The realtime ROS path stays non-blocking even when the database is
slow or unreachable.

Why a separate node?
- Centralises persistence so the realtime ROS path (vision/voice/motion) never
  touches a DB connection.
- Survives DB outages without affecting robot control.
"""
from __future__ import annotations

import os
from typing import Any, Dict, List, Optional

import rclpy

from common.doobe_node import DoobENode

from .db_writer import DBWriter


SYSTEM_COMMAND_TOPIC = "/system/command"
ROBOT_STATUS_TOPIC = "/robot/status"
DEFAULT_DSN = "postgresql://doobe:doobe_dev@127.0.0.1:5432/doobe"


def _first(seq: Optional[List[Any]]) -> Optional[Any]:
    return seq[0] if seq else None


class TelemetryNode(DoobENode):
    def __init__(self) -> None:
        super().__init__("telemetry_node")
        dsn = os.environ.get("DOOBE_DB_URL", DEFAULT_DSN)
        self._writer = DBWriter(dsn)
        self._writer.start()
        self.create_json_subscription(SYSTEM_COMMAND_TOPIC, self._on_system_command)
        self.create_json_subscription(ROBOT_STATUS_TOPIC, self._on_robot_status)
        self.get_logger().info(
            "telemetry_node alive — subscribed to "
            f"{SYSTEM_COMMAND_TOPIC}, {ROBOT_STATUS_TOPIC}; writing to {dsn}"
        )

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
