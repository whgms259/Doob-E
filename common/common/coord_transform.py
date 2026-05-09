"""Coordinate transforms — camera → robot base.

Extracted verbatim from robot_action_node.py and robot_sort_node.py
(previously duplicated in both). Pure math, no ROS dependency.
"""
from __future__ import annotations

from typing import Dict, Sequence

import numpy as np
from scipy.spatial.transform import Rotation


def wrap_short_path_deg(target_deg: float, current_deg: float = 0.0) -> float:
    """target을 current 기준 [-180, +180) 차이 안으로 wrap.

    Task-space angle은 본질적으로 360° 주기지만, IK가 wrist를 항상 short path로
    풀어준다는 보장은 없음. 현재 J6에서 가장 가까운 표현의 target을 명시적으로
    넘겨 누적 회전을 차단. current=0이면 표준 [-180, +180) 정규화와 동치.

    예) current=89°, target=269°  → -91°  (= +180° 대신 -180° 회전 의도)
        current=89°, target=88°   →  88°  (그대로)
    """
    diff = (target_deg - current_deg + 180.0) % 360.0 - 180.0
    return current_deg + diff


def coordinate_unit_scale(unit: str) -> float:
    """Multiplier to convert ``unit`` values into millimetres.

    ``"m"`` → 1000, ``"cm"`` → 10, ``"mm"`` (or anything unrecognised) → 1.
    """
    normalized = str(unit or "mm").lower()
    if normalized in {"m", "meter", "meters"}:
        return 1000.0
    if normalized in {"cm", "centimeter", "centimeters"}:
        return 10.0
    return 1.0


def coordinates_to_mm(coords: Dict[str, float], unit: str = "mm") -> Dict[str, float]:
    """Scale a ``{x, y, z}`` dict into millimetres."""
    scale = coordinate_unit_scale(unit)
    return {
        "x": float(coords["x"]) * scale,
        "y": float(coords["y"]) * scale,
        "z": float(coords["z"]) * scale,
    }


def get_robot_pose_matrix(x: float, y: float, z: float, rx: float, ry: float, rz: float) -> np.ndarray:
    """Build a 4×4 SE(3) base→gripper matrix from posx (x,y,z in mm; rx,ry,rz in deg, ZYZ Euler)."""
    rotation = Rotation.from_euler("ZYZ", [rx, ry, rz], degrees=True).as_matrix()
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = [x, y, z]
    return transform


def transform_camera_to_base(
    camera_coords: Dict[str, float],
    robot_pose: Sequence[float],
    gripper_to_camera_path: str,
    coordinate_unit: str = "mm",
) -> Dict[str, float]:
    """Transform a camera-frame point to robot-base frame, in millimetres.

    Parameters
    ----------
    camera_coords
        ``{"x", "y", "z"}`` dict in ``coordinate_unit``.
    robot_pose
        Six floats ``(x, y, z, rx, ry, rz)`` of the gripper in robot base frame
        (mm and degrees, ZYZ Euler — same convention as Doosan ``get_current_posx``).
    gripper_to_camera_path
        Path to a numpy ``.npy`` file holding the 4×4 gripper→camera calibration matrix.
    coordinate_unit
        Unit of ``camera_coords`` (``"mm"`` default).
    """
    gripper_to_camera = np.load(gripper_to_camera_path)
    coords_mm = coordinates_to_mm(camera_coords, coordinate_unit)
    camera_coord_mm = np.array([coords_mm["x"], coords_mm["y"], coords_mm["z"], 1.0])
    base_to_gripper = get_robot_pose_matrix(*robot_pose)
    base_to_camera = base_to_gripper @ gripper_to_camera
    base_coord_mm = base_to_camera @ camera_coord_mm
    return {
        "x": round(float(base_coord_mm[0]), 3),
        "y": round(float(base_coord_mm[1]), 3),
        "z": round(float(base_coord_mm[2]), 3),
    }
