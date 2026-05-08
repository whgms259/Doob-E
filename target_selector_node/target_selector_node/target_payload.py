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
            target_rz_deg = _compute_target_rz_deg(start_base, end_base)
            preview["keypoint_base_direction"] = {
                "start": start_base,
                "end": end_base,
                "image_orientation_deg": kp_direction.get("image_orientation_deg"),
                "target_rz_deg": target_rz_deg,
                "finger_offset_deg": KEYPOINT_FINGER_OFFSET_DEG,
            }
    except Exception as exc:                     # noqa: BLE001
        preview["robot_base_error"] = str(exc)
    return preview


def _compute_target_rz_deg(
    start_base: Dict[str, Any],
    end_base: Dict[str, Any],
) -> Optional[float]:
    """Wrist yaw so that the keypoint vector start→end points along +Y of base.

    theta_tool = atan2(dy, dx) — current absolute angle of the tool in base XY.
    +Y is at 90°, so the rotation needed is ``90 - theta_tool``. ``KEYPOINT_FINGER_OFFSET_DEG``
    is added on top to absorb gripper-mount rotation (calibrated empirically).

    **방향성 강제**: pose 모델이 도구별로 kpt0/kpt1을 일관되지 않게 라벨링하는 경우가
    있어 (특히 Box-end처럼 대칭형) 결과가 +Y와 -Y 사이에서 진동하는 문제가 있음.
    여기서는 ``dy < 0``이면 벡터를 180° 뒤집어 **항상 +Y쪽 반평면(dy >= 0)에서 정렬**
    되도록 강제. 이로 인해 도구의 long axis는 일관되게 ±Y 사이의 윗쪽으로만 정렬되어
    "끝점이 -Y로 가는" 케이스가 제거됨.

    Result wrapped to [-180, 180) and clamped to ``±KEYPOINT_MAX_DELTA_DEG``.
    """
    try:
        dx = float(end_base["x"]) - float(start_base["x"])
        dy = float(end_base["y"]) - float(start_base["y"])
    except (KeyError, TypeError, ValueError):
        return None
    if abs(dx) < 1e-3 and abs(dy) < 1e-3:
        return None
    # 끝점을 +Y 반평면으로 강제 (kpt0/kpt1 swap 모호성 제거).
    if dy < 0:
        dx, dy = -dx, -dy
    theta_tool = math.degrees(math.atan2(dy, dx))   # 이제 [0, 180]
    target_rz = 90.0 - theta_tool + KEYPOINT_FINGER_OFFSET_DEG
    target_rz = ((target_rz + 180.0) % 360.0) - 180.0
    if target_rz > KEYPOINT_MAX_DELTA_DEG:
        target_rz = KEYPOINT_MAX_DELTA_DEG
    elif target_rz < -KEYPOINT_MAX_DELTA_DEG:
        target_rz = -KEYPOINT_MAX_DELTA_DEG
    return round(target_rz, 2)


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
