"""DoobENode — base class all DooB-E ROS2 nodes inherit from.

Why a base class?
- Every node in this system publishes/subscribes JSON-encoded ``std_msgs/String``
  payloads. Wrapping ``json.dumps`` / ``json.loads`` once removes a repeated
  boilerplate (and a class of bugs around malformed payloads).
- The /robot/status emitter is a recurring pattern. ``make_status_emitter()``
  returns a wired ``StatusEmitter`` so action/sort nodes don't reinvent the
  publish_status helper.
- Lifecycle and logging are uniform — every node logs init params with the
  same format, and a ``run()`` helper for nodes that need a background thread.

Subclasses override behaviour, not infrastructure. See NODIFICATION_PLAN.md
section 1 (지도교수 OOP 조언) for design rationale.
"""
from __future__ import annotations

import json
from typing import Any, Callable, Dict, List, Optional

from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.subscription import Subscription
from std_msgs.msg import String

from .status_emitter import StatusEmitter


JsonCallback = Callable[[Dict[str, Any]], None]


class DoobENode(Node):
    """Base class for DooB-E ROS2 nodes.

    Subclass and override behaviour::

        class WakeWordNode(DoobENode):
            def __init__(self):
                super().__init__("wake_word_node")
                self.wake_pub = self.create_json_publisher("/voice/wake_word")

            def on_detected(self, audio_path):
                payload = WakeWordEvent(...).to_dict()
                self.publish_json(self.wake_pub, payload)
    """

    def __init__(
        self,
        node_name: str,
        *,
        namespace: Optional[str] = None,
        cli_args: Optional[List[str]] = None,
    ) -> None:
        # cli_args lets SIM_MODE callers remap topics (e.g. "tf:=/tf" so a
        # namespaced node listens on the global /tf publisher). Ignored when
        # None, so existing callers (no SIM_MODE) keep identical behavior.
        kwargs: Dict[str, Any] = {}
        if namespace:
            kwargs["namespace"] = namespace
        if cli_args is not None:
            kwargs["cli_args"] = cli_args
        super().__init__(node_name, **kwargs)

    # ---- JSON publish/subscribe ------------------------------------------

    def create_json_publisher(self, topic: str, depth: int = 10) -> Publisher:
        """Create a ``std_msgs/String`` publisher; payloads are JSON-encoded."""
        return self.create_publisher(String, topic, depth)

    def publish_json(self, publisher: Publisher, payload: Dict[str, Any]) -> None:
        """Serialize ``payload`` to JSON and publish on ``publisher``."""
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        publisher.publish(msg)

    def create_json_subscription(
        self,
        topic: str,
        callback: JsonCallback,
        depth: int = 10,
        callback_group: Optional[Any] = None,
    ) -> Subscription:
        """Subscribe to ``topic`` and auto-decode JSON before calling ``callback(dict)``.

        Bad JSON is logged at error level and dropped (callback not invoked).

        ``callback_group`` (optional) attaches the subscription to a specific
        rclpy CallbackGroup. Used for STOP/abort callbacks that must run
        concurrently with long blocking motion calls (ReentrantCallbackGroup
        + MultiThreadedExecutor pattern).
        """
        logger = self.get_logger()

        def wrapped(msg: String) -> None:
            try:
                payload = json.loads(msg.data)
            except (json.JSONDecodeError, TypeError) as exc:
                logger.error(f"[{topic}] invalid JSON: {exc}; raw={msg.data[:120]!r}")
                return
            try:
                callback(payload)
            except Exception as exc:  # noqa: BLE001 — node loop must stay alive
                logger.error(f"[{topic}] callback raised: {exc}")

        return self.create_subscription(
            String, topic, wrapped, depth, callback_group=callback_group
        )

    # ---- /robot/status convenience ---------------------------------------

    def make_status_emitter(self, topic: str = "/robot/status", depth: int = 10) -> StatusEmitter:
        """Return a StatusEmitter wired to a ROS publisher on ``topic``.

        Action and sort nodes use this to replace their hand-rolled
        ``publish_status`` methods::

            self.status = self.make_status_emitter()
            self.status.emit(state="moving", message="...")
        """
        publisher = self.create_publisher(String, topic, depth)

        def channel(payload: Dict[str, Any]) -> None:
            msg = String()
            msg.data = json.dumps(payload, ensure_ascii=False)
            publisher.publish(msg)

        return StatusEmitter(channel=channel)
