"""Target candidate payload builders for ``/robot/target_candidate``.

Verbatim from ``robot_web/server.py:511-614``. ``make_target_pose_preview``
attempts a camera→robot-base coordinate transform when the DSR API and the
gripper-to-camera calibration file are both available. When either is
missing (e.g. running target_selector_node on a machine without robot
access), the preview falls back to camera-frame only and the downstream
``robot_action_node`` performs the transform itself with its own DSR pose.
"""
from __future__ import annotations

import math
import os
import time
from typing import Any, Dict, Optional, Tuple, Union

from common.coord_transform import coordinates_to_mm, transform_camera_to_base


# ---------------------------------------------------------------------------
# Configuration — same env knobs as server.py
# ---------------------------------------------------------------------------

VISION_COORDINATE_FRAME = os.environ.get("ROBOT_VISION_COORDINATE_FRAME", "camera_depth_optical_frame")
VISION_COORDINATE_UNIT = os.environ.get("ROBOT_VISION_COORDINATE_UNIT", "mm").lower()

# Keypoint-based wrist yaw alignment (tools only).
# Goal: rotate the gripper so the tool's keypoint "end" (working tip) points
# along +Y of the robot base after picking. ``KEYPOINT_FINGER_OFFSET_DEG`` is
# the calibration tweak between the keypoint vector and the gripper finger
# axis (depends on how the gripper is mounted relative to the wrist).
KEYPOINT_YAW_ENABLED = os.environ.get("ROBOT_KEYPOINT_YAW_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
KEYPOINT_FINGER_OFFSET_DEG = float(os.environ.get("ROBOT_KEYPOINT_FINGER_OFFSET_DEG", "0.0"))
KEYPOINT_MAX_DELTA_DEG = float(os.environ.get("ROBOT_KEYPOINT_MAX_DELTA_DEG", "180.0"))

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

    If the target carries ``grasp_coordinates`` (keypoint-derived pick point
    for tools), those are preferred over the bbox-center ``coordinates``.
    Additionally, if ``keypoint_direction`` is present, the start/end
    endpoints are transformed to robot base and a wrist yaw (``target_rz_deg``)
    is computed so the keypoint "end" ends up pointing along +Y of base.
    """
    pick_coords = target.get("grasp_coordinates") or target.get("coordinates")
    pick_pixel = target.get("grasp_pixel") or target.get("pixel")
    pick_depth = target.get("grasp_depth_mm") or target.get("depth_mm")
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
        "camera_coordinates": pick_coords if source == "camera" else None,
        "pixel": pick_pixel,
        "depth_mm": pick_depth,
        "bbox": target.get("bbox"),
        "camera_unit": coordinate_unit if source == "camera" else None,
        "robot_base_coordinates": None,
        "robot_base_unit": "mm",
        "robot_pose": None,
        "calibration_path": calibration_path,
        "grasp_source": "keypoint" if target.get("grasp_coordinates") else "bbox_center",
    }

    if not pick_coords:
        return preview
    if source == "robot_base":
        preview["robot_base_coordinates"] = coordinates_to_mm(pick_coords, coordinate_unit)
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
            pick_coords, robot_pose, calibration_path, coordinate_unit,
        )
        # Keypoint-based wrist yaw — only attempted for tools that carry a
        # keypoint_direction block. Failures fall through silently; the
        # action node falls back to the current wrist yaw when target_rz_deg
        # is absent.
        kp_direction = target.get("keypoint_direction") or {}
        if KEYPOINT_YAW_ENABLED and kp_direction.get("start_camera") and kp_direction.get("end_camera"):
            start_base = transform_camera_to_base(
                kp_direction["start_camera"], robot_pose, calibration_path, coordinate_unit,
            )
            end_base = transform_camera_to_base(
                kp_direction["end_camera"], robot_pose, calibration_path, coordinate_unit,
            )
            yaws = _compute_keypoint_yaws(start_base, end_base)
            if yaws is not None:
                preview["keypoint_base_direction"] = {
                    "start": start_base,
                    "end": end_base,
                    "image_orientation_deg": kp_direction.get("image_orientation_deg"),
                    "theta_kpt_deg":  yaws["theta_kpt_deg"],
                    "pick_rz_deg":    yaws["pick_rz_deg"],
                    "drop_rz_deg":    yaws["drop_rz_deg"],
                    # Backward-compat alias used by robot_action_node (single pick path).
                    # action node has no separate drop, so it just uses pick_rz here.
                    "target_rz_deg":  yaws["pick_rz_deg"],
                    "finger_offset_deg": KEYPOINT_FINGER_OFFSET_DEG,
                }
    except Exception as exc:                     # noqa: BLE001
        preview["robot_base_error"] = str(exc)
    return preview


def _compute_keypoint_yaws(
    start_base: Dict[str, Any],
    end_base: Dict[str, Any],
) -> Optional[Dict[str, float]]:
    """Compute pick_rz and drop_rz so the tool ends up aligned with +Y at drop.

    Two values are returned:

    - ``pick_rz_deg``: wrist orientation at pick. Same formula as before
      (``90° − θ_kpt + finger_offset``) — aligns the gripper finger axis
      perpendicular to the tool's long axis so it can close.

    - ``drop_rz_deg``: wrist orientation at drop. Set so that the wrist
      rotates by ``(90° − θ_kpt)`` between pick and drop. After this rotation,
      the tool's start→end vector ends up at 90° (+Y) in the robot base frame.

    Math (after grip, tool is rigid in gripper frame):
        θ_kpt_in_gripper = θ_kpt − pick_rz                    (constant during transit)
        θ_kpt_in_base_at_drop = drop_rz + θ_kpt_in_gripper
        Solve for drop_rz so θ_kpt_in_base_at_drop = 90°:
            drop_rz = 90° − θ_kpt_in_gripper
                    = 90° − (θ_kpt − pick_rz)
                    = pick_rz + (90° − θ_kpt)

    **kpt0/kpt1 swap invariance**: pose 모델이 라벨을 swap해도(θ_kpt → θ_kpt + 180°)
    drop_rz는 360° 차이로 동일한 물리 자세가 됨 → +Y 정렬은 라벨 일관성 없어도 보존.
    pick_rz는 180° 차이가 나지만 그리퍼가 양면 대칭이라 잡기에는 무관.

    Both values wrapped to [-180, 180) and clamped to ``±KEYPOINT_MAX_DELTA_DEG``.
    Returns None if input vectors are empty or zero-length.
    """
    try:
        dx = float(end_base["x"]) - float(start_base["x"])
        dy = float(end_base["y"]) - float(start_base["y"])
    except (KeyError, TypeError, ValueError):
        return None
    if abs(dx) < 1e-3 and abs(dy) < 1e-3:
        return None
    theta_kpt = math.degrees(math.atan2(dy, dx))

    pick_rz = 90.0 - theta_kpt + KEYPOINT_FINGER_OFFSET_DEG
    drop_rz = pick_rz + (90.0 - theta_kpt)

    pick_rz = ((pick_rz + 180.0) % 360.0) - 180.0
    drop_rz = ((drop_rz + 180.0) % 360.0) - 180.0

    pick_rz = max(-KEYPOINT_MAX_DELTA_DEG, min(KEYPOINT_MAX_DELTA_DEG, pick_rz))
    drop_rz = max(-KEYPOINT_MAX_DELTA_DEG, min(KEYPOINT_MAX_DELTA_DEG, drop_rz))

    return {
        "theta_kpt_deg":  round(theta_kpt, 2),
        "pick_rz_deg":    round(pick_rz, 2),
        "drop_rz_deg":    round(drop_rz, 2),
    }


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
    kp_base = preview.get("keypoint_base_direction") or {}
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
        "grasp_source": preview.get("grasp_source"),
        "keypoints": target.get("keypoints"),
        "keypoint_direction": kp_base or None,
        "target_rz_deg": kp_base.get("target_rz_deg"),
    }
