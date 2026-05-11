"""Dialog state derivation — what the UI should display about the conversation.

This module re-runs the same matching logic as ``target_selector_node`` so
the web UI can show what the system will (or has just) decided, without
requiring a separate ROS topic for dialog. Imports the matching helpers
from ``target_selector_node`` so we don't duplicate the logic.

Behaviour mirrors ``robot_web/server.py:refresh_robot_target`` (lines 1024-
1125), but without the side effect of publishing /robot/target_candidate
or /robot/sort_task — that's target_selector_node's job. This module only
*reflects* the decision into the dialog/robot state for UI display.

Inputs: latest command + latest vision (+ optionally a hint from
target_selector about pending shortages).

Output: a partial robot-state dict to merge into ``APP_STATE.robot``.
"""
from __future__ import annotations

import time
from typing import Any, Dict, Optional

# Re-use the matching helpers — single source of truth for selection logic.
from target_selector_node.keep_selection import (
    apply_keep_selection,
    format_shortage_message,
)
from target_selector_node.matching import (
    is_pick_command,
    is_sort_command,
    select_command_target,
    target_message,
)
from target_selector_node.sort_payload import summarize_object_categories
from target_selector_node.target_payload import make_target_pose_preview
from target_selector_node.vision_history import make_stable_sort_vision


def _now_iso() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def derive_dialog_state(
    command: Optional[Dict[str, Any]],
    vision: Optional[Dict[str, Any]],
    *,
    snapshots: Optional[list] = None,
) -> Optional[Dict[str, Any]]:
    """Return a partial robot-state dict reflecting the dialog/decision state.

    Returns None when there's nothing to update (no command, no vision, etc.).

    The returned dict is meant to be **merged into APP_STATE.robot** —
    callers should NOT replace the whole robot section, since action_node /
    sort_node continue to overwrite ``state`` / ``message`` once the
    physical robot starts work.

    Possible ``state`` values produced here (legacy vocabulary, preserved):
      - ``target_preview``  — pick-able target found, awaiting confirmation
      - ``target_locked``   — pick will execute
      - ``waiting_target``  — pick command but no matching object visible
      - ``sort_pending_items`` — sort command but ``keep`` shortage
      - ``sort_requested`` — sort task will execute
    """
    if not command:
        return None
    if vision is None:
        vision = {"objects": []}

    base = {
        "topic": "/robot/status",
        "timestamp": _now_iso(),
        "raw_text": command.get("raw_text", ""),
    }

    # Reject: 처리 불가 명령. message만 안내 (state는 motion이 publish하는 값 유지).
    if command.get("action") == "reject":
        reason_label = {
            "out_of_scope": "처리할 수 없는 명령입니다",
            "ambiguous": "명령이 모호합니다",
            "noise": "잘못 들었습니다",
        }.get(command.get("reason"), "처리할 수 없는 명령입니다")
        return {
            **base,
            "message": f"{reason_label}. (입력: \"{command.get('raw_text', '')}\")",
            "current_target_id": None,
        }

    # ---- Sort branch ----------------------------------------------------
    if is_sort_command(command) and not is_pick_command(command):
        stable_vision = make_stable_sort_vision(command, vision, snapshots)
        keep_result = apply_keep_selection(stable_vision, command, locked_kept_ids=None)

        snap_meta = dict(stable_vision.get("snapshot") or {})
        snap_meta["kept_ids"] = keep_result["kept_ids"]
        snap_meta["shortages"] = keep_result["shortages"]

        if keep_result["shortages"]:
            return {
                **base,
                "state": "sort_pending_items",
                "current_target_id": None,
                "message": format_shortage_message(keep_result["shortages"]),
                "target": None,
                "target_pose_preview": {
                    "snapshot": snap_meta,
                    "object_count": len(keep_result["sortable_objects"]),
                    "kept_count": len(keep_result["kept_objects"]),
                    "shortages": keep_result["shortages"],
                    "remaining_summary": summarize_object_categories(keep_result["sortable_objects"]),
                    "frozen": False,
                },
                "task_progress": {"current": 0, "total": len(keep_result["sortable_objects"])},
            }

        kept_msg = (
            f", {len(keep_result['kept_objects'])}개 보존"
            if keep_result["kept_objects"] else ""
        )
        return {
            **base,
            "state": "sort_requested",
            "current_target_id": None,
            "message": f"최근 화면을 고정했습니다. 정리 대상 {len(keep_result['sortable_objects'])}개{kept_msg}",
            "target": None,
            "target_pose_preview": {
                "snapshot": snap_meta,
                "object_count": len(keep_result["sortable_objects"]),
                "kept_count": len(keep_result["kept_objects"]),
                "shortages": [],
                "remaining_summary": summarize_object_categories(keep_result["sortable_objects"]),
                "frozen": True,
            },
            "task_progress": {"current": 0, "total": len(keep_result["sortable_objects"])},
        }

    # ---- Pick / preview branch -----------------------------------------
    target = select_command_target(command, vision)
    if target:
        should_execute_pick = is_pick_command(command)
        preview = make_target_pose_preview(target)
        return {
            **base,
            "state": "target_locked" if should_execute_pick else "target_preview",
            "current_target_id": target.get("id"),
            "message": target_message(command, target) if should_execute_pick else "어떻게 해드릴까요?",
            "target": target,
            "target_pose_preview": preview,
            "task_progress": {"current": 0, "total": len(vision.get("objects") or [])},
        }

    if command.get("raw_text") and is_pick_command(command):
        return {
            **base,
            "state": "waiting_target",
            "current_target_id": None,
            "message": "명령 조건에 맞는 물체를 찾는 중입니다.",
        }

    return None
