"""TelemetryNode — passive recorder of doobE runtime events to PostgreSQL.

Subscribes:
- /system/command       (voice command + GPT-4o parsed intent)
- /robot/status         (high-level robot lifecycle from doobE action nodes)
- /dsr01/msg/robot_state (Doosan blackbox: joints + TCP + safety flags @ 100Hz)
- /rt_topic/*           (optional Doosan RT telemetry such as temperature/torque)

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
from typing import Any, Callable, Dict, List, Optional

import rclpy

from common.doobe_node import DoobENode

from .db_writer import DBWriter


SYSTEM_COMMAND_TOPIC = "/system/command"
ROBOT_STATUS_TOPIC = "/robot/status"
ROBOT_STATE_TOPIC = "/dsr01/msg/robot_state"
ROBOT_ERROR_TOPIC = "/dsr01/msg/robot_error"
JOINT_STATES_TOPIC = "/dsr01/joint_states"
RT_JOINT_TEMPERATURE_TOPIC = "/rt_topic/joint_temperature"
RT_ACTUAL_JOINT_TORQUE_TOPIC = "/rt_topic/actual_joint_torque"
RT_ACTUAL_MOTOR_TORQUE_TOPIC = "/rt_topic/actual_motor_torque"
WAKE_WORD_TOPIC = "/voice/wake_word"
VISION_TOPIC = "/vision/detected_objects"
TARGET_CANDIDATE_TOPIC = "/robot/target_candidate"
SORT_TASK_TOPIC = "/robot/sort_task"
ROBOT_STATE_MIN_INTERVAL_S = 1.0
RT_TELEMETRY_MIN_INTERVAL_S = 1.0
DEFAULT_DSN = "postgresql://doobe:doobe_dev@127.0.0.1:5432/doobe"


def _first(seq: Optional[List[Any]]) -> Optional[Any]:
    return seq[0] if seq else None


def _to_list(value: Any) -> List[float]:
    """Convert ROS array fields (tuple, array.array, list) to plain list[float]."""
    if value is None:
        return []
    return [float(v) for v in value]


def _sort_task_objects(payload: Dict[str, Any]) -> List[Any]:
    """Return sort-task objects across current and legacy payload shapes."""
    objects_to_sort = payload.get("objects_to_sort")
    if isinstance(objects_to_sort, list):
        return objects_to_sort

    objects = payload.get("objects")
    if isinstance(objects, list):
        return objects

    vision = payload.get("vision")
    if isinstance(vision, dict):
        vision_objects = vision.get("objects")
        if isinstance(vision_objects, list):
            return vision_objects

    return []


class TelemetryNode(DoobENode):
    def __init__(self) -> None:
        super().__init__("telemetry_node")
        dsn = os.environ.get("DOOBE_DB_URL", DEFAULT_DSN)
        self._writer = DBWriter(dsn)
        self._writer.start()
        self._last_robot_state_time = 0.0
        self._last_joint_states_time = 0.0
        self._last_rt_telemetry_times: Dict[str, float] = {}

        # JSON-based topics (std_msgs/String + JSON payloads, doobE convention)
        self.create_json_subscription(SYSTEM_COMMAND_TOPIC, self._on_system_command)
        self.create_json_subscription(ROBOT_STATUS_TOPIC, self._on_robot_status)
        self.create_json_subscription(WAKE_WORD_TOPIC, self._on_wake_word)
        self.create_json_subscription(VISION_TOPIC, self._on_vision)
        self.create_json_subscription(TARGET_CANDIDATE_TOPIC, self._on_target_candidate)
        self.create_json_subscription(SORT_TASK_TOPIC, self._on_sort_task)
        # Native dsr_msgs2 topics (lazy-loaded so the node runs without Doosan deps)
        self._subscribe_robot_state()
        self._subscribe_robot_error()
        # Fallback: standard sensor_msgs/JointState — published by Doosan even
        # when the full robot_state RT stream is disabled.
        self._subscribe_joint_states()
        # Optional Doosan RT streams. These are read-only subscriptions; if the
        # controller does not publish them yet, nothing conflicts or crashes.
        self._subscribe_rt_telemetry()

        self.get_logger().info(
            "telemetry_node alive — subscribed to /system/command, /robot/status, "
            "/voice/wake_word, /vision/detected_objects, /robot/target_candidate, "
            "/robot/sort_task, /dsr01/msg/robot_state (1Hz), /dsr01/msg/robot_error, "
            "/dsr01/joint_states, /rt_topic/{joint_temperature,actual_joint_torque,"
            "actual_motor_torque} (1Hz); "
            f"writing to {dsn}"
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

    # ---- Doosan RT telemetry (Float32MultiArray, optional) ---------------

    def _subscribe_rt_telemetry(self) -> None:
        try:
            from std_msgs.msg import Float32MultiArray
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(
                f"std_msgs.Float32MultiArray unavailable ({exc}); RT telemetry disabled"
            )
            return

        metric_topics = {
            "joint_temperature": RT_JOINT_TEMPERATURE_TOPIC,
            "actual_joint_torque": RT_ACTUAL_JOINT_TORQUE_TOPIC,
            "actual_motor_torque": RT_ACTUAL_MOTOR_TORQUE_TOPIC,
        }
        for metric_name, topic in metric_topics.items():
            self.create_subscription(
                Float32MultiArray,
                topic,
                self._make_rt_telemetry_callback(metric_name, topic),
                10,
            )

    def _make_rt_telemetry_callback(
        self,
        metric_name: str,
        topic: str,
    ) -> Callable[[Any], None]:
        def callback(msg: Any) -> None:
            self._on_rt_telemetry(metric_name, topic, msg)

        return callback

    def _on_rt_telemetry(self, metric_name: str, topic: str, msg: Any) -> None:
        now = time.monotonic()
        last_time = self._last_rt_telemetry_times.get(metric_name, 0.0)
        if now - last_time < RT_TELEMETRY_MIN_INTERVAL_S:
            return
        self._last_rt_telemetry_times[metric_name] = now

        values = _to_list(getattr(msg, "data", None))
        row = {
            "metric_name": metric_name,
            "topic": topic,
            "values": values,
            "raw_msg": {
                "source": "dsr_controller2_rt_topic",
                "sample_count": len(values),
            },
        }
        self._writer.put("robot_rt_telemetry_events", row)

    # ---- robot_error (Doosan, event-based) ------------------------------

    def _subscribe_robot_error(self) -> None:
        try:
            from dsr_msgs2.msg import RobotError
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(
                f"dsr_msgs2.RobotError unavailable ({exc}); robot_error logging disabled"
            )
            return
        self.create_subscription(RobotError, ROBOT_ERROR_TOPIC, self._on_robot_error, 10)

    # ---- joint_states (sensor_msgs, fallback for Doosan w/o full RT stream) -

    def _subscribe_joint_states(self) -> None:
        try:
            from sensor_msgs.msg import JointState
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(
                f"sensor_msgs.JointState unavailable ({exc}); joint_states logging disabled"
            )
            return
        self.create_subscription(JointState, JOINT_STATES_TOPIC, self._on_joint_states, 10)

    def _on_joint_states(self, msg: Any) -> None:
        import math
        now = time.monotonic()
        if now - self._last_joint_states_time < ROBOT_STATE_MIN_INTERVAL_S:
            return
        self._last_joint_states_time = now

        pos_rad = list(msg.position) if msg.position else []
        pos_deg = [p * 180.0 / math.pi for p in pos_rad]
        row = {
            "joint_pos_deg": pos_deg,
            "joint_vel": list(msg.velocity) if msg.velocity else [],
            "joint_torque": list(msg.effort) if msg.effort else [],
            "joint_current": [],
            "joint_temp": [],
            "tcp_pos": [],
            "tcp_vel": [],
            "robot_state": None,
            "is_estop": False,
            "raw_msg": {
                "source": "joint_states",
                "names": list(msg.name) if msg.name else [],
            },
        }
        self._writer.put("robot_telemetry", row)

    def _on_robot_error(self, msg: Any) -> None:
        # dsr_msgs2/RobotError fields: level, group, code, msg1 (per Doosan docs)
        row = {
            "code": int(getattr(msg, "code", 0) or 0),
            "level": int(getattr(msg, "level", 0) or 0),
            "group_id": int(getattr(msg, "group", 0) or 0),
            "message": str(getattr(msg, "msg1", "") or ""),
            "raw_msg": {
                "msg2": str(getattr(msg, "msg2", "") or ""),
                "msg3": str(getattr(msg, "msg3", "") or ""),
            },
        }
        self._writer.put("robot_error_events", row)

    # ---- wake_word (JSON via std_msgs/String) ---------------------------

    def _on_wake_word(self, payload: Dict[str, Any]) -> None:
        row = {
            "wake_word": payload.get("wake_word"),
            "audio_path": payload.get("audio_path"),
            "duration_sec": float(payload.get("duration_sec") or 0.0) or None,
            "raw_msg": payload,
        }
        self._writer.put("wake_word_events", row)

    # ---- vision detections ----------------------------------------------

    def _on_vision(self, payload: Dict[str, Any]) -> None:
        objects = payload.get("objects") or []
        # Keep a typed array of categories for fast SQL filtering / GROUP BY.
        categories = sorted({str(o.get("category")) for o in objects if o.get("category")})
        row = {
            "total_count": int(payload.get("total_count") or len(objects)),
            "categories": categories,
            "objects": objects,
        }
        self._writer.put("vision_events", row)

    # ---- target candidate (single-pick intent) --------------------------

    def _on_target_candidate(self, payload: Dict[str, Any]) -> None:
        # Payload shape: target_selector_node TargetPayload (best-effort field access).
        target = payload.get("target") or payload.get("candidate") or payload
        coords = (
            target.get("coordinates")
            or target.get("robot_base_coordinates")
            or target.get("camera_coordinates")
            or {}
        )
        if isinstance(coords, dict):
            xyz = [coords.get("x"), coords.get("y"), coords.get("z")]
            xyz = [float(v) for v in xyz if v is not None] or None
        else:
            xyz = _to_list(coords) or None
        row = {
            "trace_id": payload.get("command_id") or payload.get("trace_id"),
            "target_id": str(target.get("id") or "") or None,
            "target_label": (
                target.get("label")
                or target.get("name")
                or target.get("category")
            ),
            "target_xyz": xyz,
            "payload": payload,
        }
        self._writer.put("target_candidate_events", row)

    # ---- sort task (batch sort intent) ----------------------------------

    def _on_sort_task(self, payload: Dict[str, Any]) -> None:
        objects = _sort_task_objects(payload)
        command = payload.get("command") or {}
        row = {
            "trace_id": command.get("command_id") or payload.get("trace_id"),
            "object_count": int(len(objects)),
            "payload": payload,
        }
        self._writer.put("sort_task_events", row)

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
