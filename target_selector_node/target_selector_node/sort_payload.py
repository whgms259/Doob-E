"""Sort task payload builder for ``/robot/sort_task``.

Verbatim from ``robot_web/server.py:855-893``. Each object in the stable
vision gets an attached ``target_pose_preview`` (camera→base transform
attempt) so robot_sort_node can choose between camera and base coordinates
without re-doing the lookup.

Tool orientation override
-------------------------
For tools that come with a keypoint-based direction (Doob-E6-Keypoint), we
surface an explicit ``pick_rz_override`` / ``drop_rz_override`` on the
object so the executor (robot_sort_node) can ignore the box-defined rz and
force the gripper to keep the tool aligned (tip=+Y, handle=-Y) all the way
from pick → carry → place. Non-tool objects do *not* get these fields, so
the existing OBB-based ``grasp_yaw_offset_deg`` path stays intact.
"""
from __future__ import annotations

import time
from typing import Any, Dict, List, Optional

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


def _tool_rz_overrides(
    obj: Dict[str, Any],
    preview: Dict[str, Any],
) -> Dict[str, Optional[float]]:
    """Decide pick_rz_override / drop_rz_override for a single object.

    Only tools with a successfully computed keypoint-based ``target_rz_deg``
    get overrides. Both pick and drop use the same rz so the gripper does
    not rotate during transit — the tool stays tip=+Y / handle=-Y all the
    way from the workbench into the storage slot.

    Returns an empty dict for non-tools or when the keypoint pipeline failed
    (visibility too low, calibration missing, etc.). Empty dict means
    "executor falls back to existing OBB behaviour".
    """
    if obj.get("category") != "tool":
        return {}
    kp_dir = preview.get("keypoint_base_direction") or {}
    pick_rz = kp_dir.get("pick_rz_deg")
    drop_rz = kp_dir.get("drop_rz_deg")
    # Backward fallback: if the new fields aren't present (older preview),
    # use target_rz_deg for both (preserves previous behaviour).
    if pick_rz is None or drop_rz is None:
        legacy = kp_dir.get("target_rz_deg")
        if legacy is None:
            return {}
        pick_rz = legacy if pick_rz is None else pick_rz
        drop_rz = legacy if drop_rz is None else drop_rz
    return {
        "pick_rz_override": float(pick_rz),
        "drop_rz_override": float(drop_rz),
        "rz_override_source": "keypoint",
    }


def make_sort_task(
    command: Dict[str, Any],
    vision: Dict[str, Any],
) -> Dict[str, Any]:
    """Build the ``/robot/sort_task`` JSON payload.

    Each object gets an attached ``target_pose_preview`` (camera→base
    transform attempt) and the original command is bundled along. Tool
    objects with a valid keypoint direction also receive
    ``pick_rz_override`` / ``drop_rz_override`` so the executor keeps them
    pointing tip=+Y throughout the place sequence.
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
            **_tool_rz_overrides(obj, preview),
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
