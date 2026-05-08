"""StatusEmitter — channel-injectable /robot/status publisher.

Adapted from sungyu's ``pick_place_module.py`` pattern. The emitter does not
care whether the channel is stdout (for tests / scripts), a ROS2 publisher
callable, or any other sink — it just builds a validated ``RobotStatus``
dict and hands it off.

Typical wiring inside a ROS2 node::

    self._status_pub = self.create_publisher(String, "/robot/status", 10)

    def _publish(payload):
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._status_pub.publish(msg)

    self.status = StatusEmitter(channel=_publish)

    # later:
    self.status.emit(state="moving", phase="approach_reached",
                     current_target_id="obj_001",
                     task_progress={"current": 1, "total": 3},
                     message="...")

For unit tests / dry runs, pass ``channel="stdout"`` or a list-appender.
"""
from __future__ import annotations

import json
from typing import Any, Callable, Dict, Optional, Union

from .interfaces import RobotStatus, RobotStatusError, TaskProgress


Channel = Union[str, Callable[[Dict[str, Any]], None]]


class StatusEmitter:
    """Validate-then-send wrapper around /robot/status payloads."""

    def __init__(self, channel: Channel = "stdout") -> None:
        self.channel = channel

    # ---- public emit API --------------------------------------------------

    def emit(
        self,
        *,
        state: str,
        message: str = "",
        phase: Optional[str] = None,
        current_target_id: Optional[str] = None,
        task_progress: Union[TaskProgress, Dict[str, int], None] = None,
        raw_text: str = "",
        error: Union[RobotStatusError, Dict[str, Any], None] = None,
    ) -> Dict[str, Any]:
        """Build a validated RobotStatus and dispatch via ``self.channel``.

        Returns the dict that was sent (useful for assertions in tests).
        Raises ``ValueError`` if ``state`` is outside the strict 5-enum.
        """
        progress: Optional[TaskProgress]
        if task_progress is None:
            progress = None
        elif isinstance(task_progress, TaskProgress):
            progress = task_progress
        else:
            progress = TaskProgress.from_dict(task_progress)

        err: Optional[RobotStatusError]
        if error is None:
            err = None
        elif isinstance(error, RobotStatusError):
            err = error
        else:
            err = RobotStatusError.from_dict(error)

        status = RobotStatus(
            state=state,
            phase=phase,
            current_target_id=current_target_id,
            task_progress=progress,
            message=message,
            raw_text=raw_text,
            error=err,
        )
        payload = status.to_dict()
        self._send(payload)
        return payload

    # ---- channel dispatch -------------------------------------------------

    def _send(self, payload: Dict[str, Any]) -> None:
        if self.channel == "stdout":
            print(json.dumps(payload, ensure_ascii=False))
            return
        if callable(self.channel):
            self.channel(payload)
            return
        raise ValueError(
            f"Unsupported StatusEmitter channel: {self.channel!r}. "
            "Use 'stdout' or a callable(dict) -> None."
        )
