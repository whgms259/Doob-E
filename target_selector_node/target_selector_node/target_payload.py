"""Target candidate payload builders for ``/robot/target_candidate``.

Verbatim from ``robot_web/server.py:511-614``. ``make_target_pose_preview``
attempts a camera→robot-base coordinate transform when the DSR API and the
gripper-to-camera calibration file are both available. When either is
missing (e.g. running target_selector_node on a machine without robot
access), the preview falls back to camera-frame only and the downstream
``robot_action_node`` performs the transform itself with its own DSR pose.
"""
from __future__ import annotations

import os
import time
from typing import Any, Dict, Optional, Tuple, Union

from common.coord_transform import coordinates_to_mm, transform_camera_to_base


# ---------------------------------------------------------------------------
# Configuration — same env knobs as server.py
# ---------------------------------------------------------------------------

VISION_COORDINATE_FRAME = os.environ.get("ROBOT_VISION_COORDINATE_FRAME", "camera_depth_optical_frame")
VISION_COORDINATE_UNIT = os.environ.get("ROBOT_VISION_COORDINATE_UNIT", "mm").lower()

# Calibration matrix is shipped inside the workspace (src/calibration/T_gripper2camera.npy)
# so target_selector + robot executors all see the same fixed version. Override via
# ROBOT_GRIPPER_TO_CAMERA env var if a different file is needed.
_DEFAULT_CALIB_PATH = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "..", "calibration", "T_gripper2camera.npy")
)
GRIPPER_TO_CAMERA_PATH = os.environ.get("ROBOT_GRIPPER_TO_CAMERA", _DEFAULT_CALIB_PATH)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def is_robot_base_frame(frame: Optional[str]) -> bool:
    """True if the frame name names the robot base (rather than a camera frame)."""
    normalized = str(frame or "").lower()
    return normalized in {"robot_base", "base", "dsr_base", "base_link", "robot"} \
        or normalized.endswith("/base_link")


def _get_current_robot_pose_optional() -> Union[list, Tuple[None, str]]:
    """Try to fetch the live DSR pose. Returns ``[x, y, z, rx, ry, rz]`` or
    ``(None, error_str)`` when the DSR API is unavailable in this process.
    """
    try:
        from DSR_ROBOT2 import get_current_posx   # type: ignore[import]
        return list(get_current_posx()[0])
    except Exception as exc:                     # noqa: BLE001
        return None, str(exc)


# ---------------------------------------------------------------------------
# Pose preview — camera→base transform attempt
# ---------------------------------------------------------------------------

def make_target_pose_preview(
    target: Dict[str, Any],
    *,
    calibration_path: str = GRIPPER_TO_CAMERA_PATH,
    coordinate_frame_default: str = VISION_COORDINATE_FRAME,
    coordinate_unit_default: str = VISION_COORDINATE_UNIT,
) -> Dict[str, Any]:
    """Build the ``target_pose_preview`` block attached to target_candidate / sort_task.

    When the target is already in robot-base frame, just rescale to mm.
    When the target is camera-frame, attempt the transform if calibration +
    DSR pose are both available; otherwise leave ``robot_base_coordinates``
    null and record the reason in ``robot_base_error`` for downstream nodes.
    """
    coords = target.get("coordinates")
    coordinate_unit = str(
        target.get("coordinate_unit") or target.get("camera_unit") or coordinate_unit_default
    ).lower()
    coordinate_frame = target.get("coordinate_frame") or target.get("frame_id") or coordinate_frame_default
    source = "robot_base" if is_robot_base_frame(coordinate_frame) else "camera"
    preview: Dict[str, Any] = {
        "source": source,
        "object_id": target.get("id"),
        "coordinate_frame": coordinate_frame,
        "coordinate_unit": coordinate_unit,
        "camera_coordinates": coords if source == "camera" else None,
        "pixel": target.get("pixel"),
        "depth_mm": target.get("depth_mm"),
        "bbox": target.get("bbox"),
        "camera_unit": coordinate_unit if source == "camera" else None,
        "robot_base_coordinates": None,
        "robot_base_unit": "mm",
        "robot_pose": None,
        "calibration_path": calibration_path,
    }

    if not coords:
        return preview
    if source == "robot_base":
        preview["robot_base_coordinates"] = coordinates_to_mm(coords, coordinate_unit)
        return preview

    if not os.path.exists(calibration_path):
        preview["robot_base_error"] = "calibration_file_missing"
        return preview

    pose_result = _get_current_robot_pose_optional()
    if isinstance(pose_result, tuple):
        robot_pose, error = pose_result
    else:
        robot_pose, error = pose_result, None
    if not robot_pose:
        preview["robot_base_error"] = error or "robot_pose_unavailable"
        return preview

    try:
        preview["robot_pose"] = robot_pose
        preview["robot_base_coordinates"] = transform_camera_to_base(
            coords, robot_pose, calibration_path, coordinate_unit,
        )
    except Exception as exc:                     # noqa: BLE001
        preview["robot_base_error"] = str(exc)
    return preview


# ---------------------------------------------------------------------------
# Final candidate dict
# ---------------------------------------------------------------------------

def _now_iso() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def make_target_candidate(
    command: Dict[str, Any],
    target: Dict[str, Any],
    preview: Dict[str, Any],
) -> Dict[str, Any]:
    """Build the JSON payload published on ``/robot/target_candidate``."""
    return {
        "topic": "/robot/target_candidate",
        "timestamp": _now_iso(),
        "command_id": command.get("command_id"),
        "raw_text": command.get("raw_text"),
        "object_id": target.get("id"),
        "category": target.get("category"),
        "name": target.get("name"),
        "color": target.get("color"),
        "shape": target.get("shape"),
        "confidence": target.get("confidence"),
        "coordinate_frame": preview.get("coordinate_frame"),
        "coordinate_unit": preview.get("coordinate_unit"),
        "camera_coordinates": preview.get("camera_coordinates"),
        "camera_unit": preview.get("camera_unit"),
        "robot_base_coordinates": preview.get("robot_base_coordinates"),
        "robot_base_unit": preview.get("robot_base_unit"),
        "pixel": preview.get("pixel"),
        "depth_mm": preview.get("depth_mm"),
        "bbox": preview.get("bbox"),
    }
