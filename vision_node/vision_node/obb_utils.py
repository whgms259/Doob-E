"""OBB (oriented bounding box) → gripper yaw conversion.

Verbatim from ``robot_web/server.py:115-123, 491-508``. Pure math — no
rclpy / numpy dependency.
"""
from __future__ import annotations

import os
from typing import Optional


# ---------------------------------------------------------------------------
# Configuration — module-level so VisionNode can override per env at startup.
# ---------------------------------------------------------------------------

OBB_GRASP_ENABLE = {
    cat.strip().lower()
    for cat in os.environ.get("ROBOT_OBB_GRASP_ENABLE", "tool,bolt").split(",")
    if cat.strip()
}
OBB_FINGER_PERP = os.environ.get("ROBOT_OBB_FINGER_PERP", "1").lower() not in {"0", "false", "no", "off"}
OBB_YAW_OFFSET_DEG = float(os.environ.get("ROBOT_OBB_YAW_OFFSET_DEG", "0.0"))
OBB_MAX_DELTA_DEG = float(os.environ.get("ROBOT_OBB_MAX_DELTA_DEG", "90.0"))
OBB_TOOL_FLIP_180 = {
    name.strip().lower()
    for name in os.environ.get("ROBOT_OBB_TOOL_FLIP_180", "").split(",")
    if name.strip()
}


def normalize_grasp_yaw_deg(
    angle_deg: Optional[float],
    category: Optional[str],
    name: Optional[str] = None,
) -> Optional[float]:
    """OBB image angle → gripper-wrist yaw offset (deg). Returns None when not applicable.

    The pipeline:
    1. Skip categories outside ``OBB_GRASP_ENABLE`` (default: tool, bolt).
    2. Add 90° if ``OBB_FINGER_PERP`` is on (gripper finger axis is perpendicular
       to the OBB long axis).
    3. Add tunable ``OBB_YAW_OFFSET_DEG`` (calibration tweak).
    4. Wrap into [-90, 90).
    5. Clamp to ``±OBB_MAX_DELTA_DEG``.
    6. If the tool name is in ``OBB_TOOL_FLIP_180`` (e.g. driver tip pointing
       wrong way), flip 180°.
    7. Round to 0.01°.
    """
    if angle_deg is None:
        return None
    if category not in OBB_GRASP_ENABLE:
        return None
    yaw = float(angle_deg)
    if OBB_FINGER_PERP:
        yaw += 90.0
    yaw += OBB_YAW_OFFSET_DEG
    yaw = ((yaw + 90.0) % 180.0) - 90.0
    if yaw > OBB_MAX_DELTA_DEG:
        yaw = OBB_MAX_DELTA_DEG
    elif yaw < -OBB_MAX_DELTA_DEG:
        yaw = -OBB_MAX_DELTA_DEG
    if name and str(name).lower() in OBB_TOOL_FLIP_180:
        yaw += 180.0
    return round(yaw, 2)
