"""Coordinate transforms — camera → robot base.

Extracted verbatim from robot_action_node.py and robot_sort_node.py
(previously duplicated in both). Pure math, no ROS dependency.
"""
from __future__ import annotations

from typing import Dict, Sequence, Union

import numpy as np
from scipy.spatial.transform import Rotation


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
    gripper_to_camera: Union[str, np.ndarray],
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
    gripper_to_camera
        Either a path (str) to a ``.npy`` file or a 4×4 numpy array directly.
        SIM_MODE callers pass a TF-derived matrix; real-robot callers pass the
        hand-eye calibration ``.npy`` path.
    coordinate_unit
        Unit of ``camera_coords`` (``"mm"`` default).
    """
    if isinstance(gripper_to_camera, str):
        gripper_to_camera = np.load(gripper_to_camera)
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
