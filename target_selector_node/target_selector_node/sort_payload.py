"""Sort task payload builder for ``/robot/sort_task``.

Verbatim from ``robot_web/server.py:855-893``. Each object in the stable
vision gets an attached ``target_pose_preview`` (camera→base transform
attempt) so robot_sort_node can choose between camera and base coordinates
without re-doing the lookup.
"""
from __future__ import annotations

import time
from typing import Any, Dict, List

from common.object_selector import object_is_excluded

from .target_payload import make_target_pose_preview


def _now_iso() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def summarize_object_categories(objects: List[Dict[str, Any]]) -> Dict[str, int]:
    """``{bolt: n, nut: n, tool: n, total: n, [extras...]: n}`` count summary."""
    summary: Dict[str, int] = {"bolt": 0, "nut": 0, "tool": 0, "total": 0}
    for obj in objects or []:
        category = obj.get("category") or "unknown"
        if category not in summary:
            summary[category] = 0
        summary[category] += 1
        summary["total"] += 1
    return summary


def make_sort_task(
    command: Dict[str, Any],
    vision: Dict[str, Any],
) -> Dict[str, Any]:
    """Build the ``/robot/sort_task`` JSON payload.

    Each object gets an attached ``target_pose_preview`` (camera→base
    transform attempt) and the original command is bundled along.
    """
    objects: List[Dict[str, Any]] = []
    for obj in (vision.get("objects") or []):
        if object_is_excluded(obj, command.get("exclude")):
            continue
        preview = make_target_pose_preview(obj)
        objects.append({
            **obj,
            "target_pose_preview": preview,
            "robot_base_coordinates": preview.get("robot_base_coordinates"),
            "robot_base_unit": preview.get("robot_base_unit"),
            "camera_coordinates": preview.get("camera_coordinates"),
            "camera_unit": preview.get("camera_unit"),
            "coordinate_frame": preview.get("coordinate_frame"),
            "coordinate_unit": preview.get("coordinate_unit"),
            "robot_base_error": preview.get("robot_base_error"),
        })
    return {
        "topic": "/robot/sort_task",
        "timestamp": _now_iso(),
        "snapshot": vision.get("snapshot"),
        "command": command,
        "vision": {
            **vision,
            "objects": objects,
            "total_count": len(objects),
        },
    }
