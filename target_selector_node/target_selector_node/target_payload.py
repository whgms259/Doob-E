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

from common.coord_transform import coordinates_to_mm, transform_camera_to_base, wrap_short_path_deg


# ---------------------------------------------------------------------------
# Configuration — same env knobs as server.py
# ---------------------------------------------------------------------------

VISION_COORDINATE_FRAME = os.environ.get("ROBOT_VISION_COORDINATE_FRAME", "camera_depth_optical_frame")
VISION_COORDINATE_UNIT = os.environ.get("ROBOT_VISION_COORDINATE_UNIT", "mm").lower()

# Keypoint-based wrist yaw alignment (tools only).
# 키포인트 start/end를 robot base frame으로 변환 후, "end"(working tip)이 base의
# +Y를 향하도록 손목 yaw를 계산. ``KEYPOINT_FINGER_OFFSET_DEG``는 keypoint 벡터와
# 그리퍼 finger 축 사이 캘리브 보정 (그리퍼 마운트 회전 흡수).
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
    """
    # 도구 + keypoint 매칭 성공 시 grasp_* 우선 (white star 위치). 그 외 nut/bolt 등은
    # bbox 중심 fallback. 도구의 더 자연스러운 picking (망치 손잡이, 드라이버 손잡이 등).
    coords = target.get("grasp_coordinates") or target.get("coordinates")
    pick_pixel = target.get("grasp_pixel") or target.get("pixel")
    pick_depth = target.get("grasp_depth_mm") or target.get("depth_mm")
    grasp_source = "keypoint" if target.get("grasp_coordinates") else "bbox_center"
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
        "pixel": pick_pixel,
        "depth_mm": pick_depth,
        "bbox": target.get("bbox"),
        "camera_unit": coordinate_unit if source == "camera" else None,
        "robot_base_coordinates": None,
        "robot_base_unit": "mm",
        "robot_pose": None,
        "calibration_path": calibration_path,
        "grasp_source": grasp_source,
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
        # 키포인트 기반 wrist yaw — 도구만, keypoint_direction이 있을 때만 시도.
        # 실패 시 silently skip (downstream에서 keypoint_base_direction 부재 = OBB fallback).
        kp_direction = target.get("keypoint_direction") or {}
        if KEYPOINT_YAW_ENABLED and kp_direction:
            start_cam = kp_direction.get("start_camera")
            end_cam = kp_direction.get("end_camera")
            if not start_cam or not end_cam:
                # 키포인트 dict가 있긴 한데 3D unprojection 실패 (depth 0 등)
                # → 어떤 키가 있는지 진단 메시지로 surface (downstream motion 로그에 표시)
                preview["keypoint_base_error"] = (
                    f"start/end_camera missing. kp_dir keys: {sorted(kp_direction.keys())}"
                )
            else:
                try:
                    start_base = transform_camera_to_base(
                        start_cam, robot_pose, calibration_path, coordinate_unit,
                    )
                    end_base = transform_camera_to_base(
                        end_cam, robot_pose, calibration_path, coordinate_unit,
                    )
                    # 사용자 spec (2026-05-08):
                    #   머리가 +Y → 기준좌표(슬롯 c) 방향대로 drop (flip 0)
                    #   머리가 -Y → 기준좌표에서 yaw 180° 돌려서 drop (flip 180)
                    # base frame에서 end.y(머리) - start.y(꼬리) 부호로 결정.
                    dy = float(end_base["y"]) - float(start_base["y"])
                    drop_rz_flip_deg = 0.0 if dy > 0 else 180.0
                    preview["keypoint_base_direction"] = {
                        "start": start_base,
                        "end": end_base,
                        "dy_base": round(dy, 2),
                        "image_orientation_deg": kp_direction.get("image_orientation_deg"),
                        "drop_rz_flip_deg": drop_rz_flip_deg,
                    }
                except Exception as exc:                     # noqa: BLE001
                    preview["keypoint_base_error"] = f"{type(exc).__name__}: {exc}"
    except Exception as exc:                     # noqa: BLE001
        preview["robot_base_error"] = str(exc)
    return preview


def _compute_target_rz_deg(
    start_base: Dict[str, Any],
    end_base: Dict[str, Any],
) -> Optional[float]:
    """Wrist yaw to align keypoint vector start→end with +Y of base.

    theta_tool = atan2(dy, dx) — base XY 평면에서 도구 현재 방향.
    +Y가 90°이므로 회전량 = ``90 - theta_tool``. ``KEYPOINT_FINGER_OFFSET_DEG``는
    그리퍼 마운트 회전 흡수 (env로 캘리브). [-180, 180)으로 wrap, ``±KEYPOINT_MAX_DELTA_DEG``로 클램프.
    """
    try:
        dx = float(end_base["x"]) - float(start_base["x"])
        dy = float(end_base["y"]) - float(start_base["y"])
    except (KeyError, TypeError, ValueError):
        return None
    if abs(dx) < 1e-3 and abs(dy) < 1e-3:
        return None
    theta_tool = math.degrees(math.atan2(dy, dx))
    target_rz = 90.0 - theta_tool + KEYPOINT_FINGER_OFFSET_DEG
    target_rz = wrap_short_path_deg(target_rz)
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
    payload = {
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
    # OBB rotation + Pose keypoint 필드 — 주로 도구 detection에만 존재. None이면 omit.
    # robot_motion_node가 drop yaw 결정에 keypoint_base_direction.target_rz_deg를 사용.
    for opt_key in (
        "grasp_yaw_offset_deg",
        "keypoints",
        "grasp_coordinates",
        "grasp_pixel",
        "grasp_depth_mm",
        "keypoint_direction",
    ):
        if target.get(opt_key) is not None:
            payload[opt_key] = target[opt_key]
    # base-frame keypoint 결과는 preview에 들어 있음 — 단발 pick 흐름에선 motion_node가
    # /robot/target_candidate에서 직접 못 보므로 명시적으로 surface.
    if preview.get("keypoint_base_direction") is not None:
        payload["keypoint_base_direction"] = preview["keypoint_base_direction"]
    return payload
