#!/usr/bin/env python3
"""TargetSelectorNode — command × vision → target_candidate / sort_task.

Behaviour (preserved from ``robot_web/server.py``):

  - Buffer the latest /system/command + /vision/detected_objects
  - On a new command (deduped by ``command_id``), classify pick vs sort:
      * pick → ``select_command_target`` → publish ``/robot/target_candidate``
      * sort → vision-history stabilization + ``apply_keep_selection``
              → publish ``/robot/sort_task``
  - When sort would be short on items (per ``keep`` rules), buffer it
    as ``pending_sort`` and re-evaluate on each vision update —
    auto-publishing once the shortage clears.
  - While the robot is mid-sort (per ``/robot/status`` state), pause
    pending-sort re-evaluation so in-flight motion doesn't get re-triggered.

What this node *does not* do (deferred to ``web_bridge_node``, Phase 1.5):
  - Dialog state machine (``target_preview`` / ``waiting_target`` /
    ``target_locked`` / ``sort_pending_items``) — UI concern only
  - APP_STATE / HTTP exposure
"""
from __future__ import annotations

from typing import Any, Dict, List, Optional

import rclpy

from common.doobe_node import DoobENode
from common.interfaces import Command

from .keep_selection import apply_keep_selection, format_shortage_message
from .matching import (
    is_pick_command,
    is_sort_command,
    select_command_target,
)
from .sort_payload import make_sort_task
from .target_payload import make_target_candidate, make_target_pose_preview
from .vision_history import VisionHistory, make_stable_sort_vision


# ---------------------------------------------------------------------------
# Robot states during which sort task is in flight — vision shouldn't trigger
# new pending-sort dispatches. (Verbatim from server.py:916-925.)
# These are pre-migration values; once Phase 1.5 migrates state vocabulary
# to the strict 5-enum + phase, this set will reduce to {moving, picking,
# placing} or be replaced by a phase-aware predicate.
# ---------------------------------------------------------------------------

SORT_WORK_STATES = {
    "sort_requested",
    "sorting",
    "sort_item_ready",
    "moving",
    "picking",
    "placing",
    "sort_item_done",
}


class TargetSelectorNode(DoobENode):
    def __init__(self) -> None:
        super().__init__("target_selector_node")

        # ---- ROS I/O ----
        self.target_pub = self.create_json_publisher("/robot/target_candidate")
        self.sort_pub = self.create_json_publisher("/robot/sort_task")
        self.create_json_subscription("/system/command", self._on_command)
        self.create_json_subscription("/vision/detected_objects", self._on_vision)
        self.create_json_subscription("/robot/status", self._on_robot_status)

        # ---- runtime state ----
        self.history = VisionHistory()
        self.last_vision: Optional[Dict[str, Any]] = None
        self.last_command_id: Optional[str] = None
        self.pending_sort: Optional[Dict[str, Any]] = None  # {"command": ..., "locked_kept_ids": [...]}
        self.sort_work_in_progress: bool = False
        # 명령 시점 baseline + recent history union으로 카메라 occlusion 시 매칭 유지.
        self.sort_baseline_snapshots: List[Dict[str, Any]] = []

        self.get_logger().info(
            "target_selector_node ready — "
            "subs: /system/command, /vision/detected_objects, /robot/status. "
            "pubs: /robot/target_candidate, /robot/sort_task."
        )

    # ---- subscriptions ---------------------------------------------------

    def _on_robot_status(self, payload: Dict[str, Any]) -> None:
        state = payload.get("state")
        was_busy = self.sort_work_in_progress
        self.sort_work_in_progress = state in SORT_WORK_STATES
        if was_busy != self.sort_work_in_progress:
            self.get_logger().info(
                f"sort_work_in_progress={self.sort_work_in_progress} (state={state})"
            )

    def _on_vision(self, payload: Dict[str, Any]) -> None:
        self.history.remember(payload)
        self.last_vision = payload
        # Sort is in flight — robot is moving objects around; don't re-evaluate
        # pending sort until robot state leaves SORT_WORK_STATES.
        if self.sort_work_in_progress:
            return
        if self.pending_sort is not None:
            self._reevaluate_pending_sort()

    def _on_command(self, payload: Dict[str, Any]) -> None:
        # Validate against Interface 2 dataclass first.
        try:
            command_obj = Command.from_dict(payload)
        except (KeyError, ValueError, TypeError) as exc:
            self.get_logger().error(f"bad /system/command: {exc}")
            return
        command = command_obj.to_dict()

        cid = command.get("command_id")
        # Dedupe by command_id — process each command exactly once.
        if cid and cid == self.last_command_id:
            return
        self.last_command_id = cid

        # Reject: out_of_scope 등 처리 불가 명령. 무동작 (publish 0, baseline·pending 그대로).
        # web_bridge dialog가 안내 메시지를 UI에 표시.
        if command_obj.action == "reject":
            self.get_logger().info(
                f"reject: {command_obj.reason or 'unknown'} — raw_text='{command.get('raw_text', '')}'"
            )
            return

        # Stop overrides any pending sort and never publishes a target.
        if command_obj.action == "stop":
            if self.pending_sort is not None:
                self.get_logger().info("stop received — clearing pending sort")
                self.pending_sort = None
            self.sort_baseline_snapshots = []
            stop_task = make_sort_task(command, {"objects": [], "total_count": 0})
            self.publish_json(self.sort_pub, stop_task)
            return

        if self.last_vision is None:
            self.get_logger().warning(
                f"command_id={cid} received but no /vision yet — dropping"
            )
            return

        if is_pick_command(command):
            self._dispatch_pick(command)
        elif command.get("action") == "deliver":
            # 도구 비치 — sort와 동일 토픽이지만 motion이 action 보고 분기.
            # tool_names에 해당하는 도구만 vision에서 골라 sort_task 페이로드로 publish.
            self._dispatch_sort(command)
        elif is_sort_command(command):
            self._dispatch_sort(command)
        else:
            self.get_logger().info(
                f"command action={command_obj.action} is neither pick nor sort — no dispatch"
            )

    # ---- pick dispatch ---------------------------------------------------

    def _dispatch_pick(self, command: Dict[str, Any]) -> None:
        target = select_command_target(command, self.last_vision or {})
        if target is None:
            self.get_logger().info(
                f"pick: no target matched (command_id={command.get('command_id')})"
            )
            return
        preview = make_target_pose_preview(target)
        candidate = make_target_candidate(command, target, preview)
        self.publish_json(self.target_pub, candidate)
        self.get_logger().info(
            f"pick: published target_candidate id={target.get('id')} "
            f"category={target.get('category')} color={target.get('color')}"
        )

    # ---- sort dispatch ---------------------------------------------------

    def _dispatch_sort(self, command: Dict[str, Any]) -> None:
        # New sort command supersedes any pending one.
        self.pending_sort = None

        # 새 sort 명령 진입 시점에 baseline 캡처 (작업대 초기 상태 동결).
        snapshots = self.history.recent() or (
            [self.last_vision] if self.last_vision else []
        )
        self.sort_baseline_snapshots = snapshots

        stable = make_stable_sort_vision(command, self.last_vision or {}, snapshots)
        keep_result = apply_keep_selection(stable, command, locked_kept_ids=[])

        if keep_result["shortages"]:
            # Hold this command as pending; re-evaluate on each vision update.
            self.pending_sort = {
                "command": command,
                "locked_kept_ids": keep_result["kept_ids"],
                "stable": stable,
            }
            self.get_logger().warning(
                f"sort: shortages → pending. "
                f"{format_shortage_message(keep_result['shortages'])}"
            )
            return

        self._publish_sort_task(command, stable, keep_result["sortable_objects"])

    def _reevaluate_pending_sort(self) -> None:
        """Vision update tick — try to satisfy a pending sort."""
        if self.pending_sort is None:
            return
        command = self.pending_sort["command"]
        locked = self.pending_sort["locked_kept_ids"]
        snapshots = list(self.sort_baseline_snapshots) + self.history.recent()
        stable = make_stable_sort_vision(command, self.last_vision or {}, snapshots)
        keep_result = apply_keep_selection(stable, command, locked_kept_ids=locked)

        # Carry kept_ids forward for the next iteration's stability anchor.
        self.pending_sort["locked_kept_ids"] = keep_result["kept_ids"]
        self.pending_sort["stable"] = stable

        if keep_result["shortages"]:
            return

        self.get_logger().info(
            f"sort: pending shortages cleared — publishing task "
            f"(command_id={command.get('command_id')})"
        )
        self._publish_sort_task(command, stable, keep_result["sortable_objects"])
        self.pending_sort = None

    def _publish_sort_task(
        self,
        command: Dict[str, Any],
        stable_vision: Dict[str, Any],
        sortable_objects: List[Dict[str, Any]],
    ) -> None:
        sortable_vision = {
            **stable_vision,
            "objects": sortable_objects,
            "total_count": len(sortable_objects),
        }
        task = make_sort_task(command, sortable_vision)
        self.publish_json(self.sort_pub, task)
        self.get_logger().info(
            f"sort: published sort_task — "
            f"command_id={command.get('command_id')} "
            f"objects={len(sortable_objects)}"
        )


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None) -> None:
    rclpy.init(args=args)
    node = TargetSelectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
