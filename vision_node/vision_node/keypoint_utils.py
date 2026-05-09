"""Keypoint-based grasp point + orientation derivation for tools.

Pose model (Doob-E6-Keypoint) outputs 4 keypoints per tool. Their meaning
(verified by inspecting the training labels in 0501/0613/0619 samples):

  Box-end (0):  k0=ring A center, k1=ring B center, k2/k3=unused
  Driver  (1):  k0=handle butt,    k1=tip (silver),  k2/k3=unused
  Hammer  (2):  k0=handle butt,    k1=neck,          k2/k3=head edges
  Monkey  (3):  k0=handle butt,    k1/k2/k3=jaw region
  Pliers  (4):  k0/k1=handle ends, k2=pivot,         k3=jaw tip

This module derives, in image (pixel) coordinates:
  - ``grasp_pixel``: where the gripper should descend
  - ``direction_start_pixel`` / ``direction_end_pixel``: the orientation
    vector. ``end`` is the "working end" — by convention this is what we
    align to ``+Y`` of the robot base in target_selector_node.

3D unprojection happens in vision_node using the same depth + intrinsics
machinery that the bbox center uses.
"""
from __future__ import annotations

import math
import os
from typing import Any, Dict, List, Optional, Tuple


# ---------------------------------------------------------------------------
# Grip ratios — env-overridable. t∈[0,1]; 0=at start kpt, 1=at end kpt.
# ---------------------------------------------------------------------------

HAMMER_GRIP_RATIO  = float(os.environ.get("ROBOT_HAMMER_GRIP_RATIO",  "0.7"))
DRIVER_GRIP_RATIO  = float(os.environ.get("ROBOT_DRIVER_GRIP_RATIO",  "0.7"))
MONKEY_GRIP_RATIO  = float(os.environ.get("ROBOT_MONKEY_GRIP_RATIO",  "0.4"))
BOX_END_GRIP_RATIO = float(os.environ.get("ROBOT_BOX_END_GRIP_RATIO", "0.5"))


_Point = Tuple[float, float]


def _kpt(keypoints: List[Dict[str, Any]], i: int) -> Optional[_Point]:
    """Return ``(x, y)`` for keypoint ``i`` if visible, else None."""
    if i >= len(keypoints):
        return None
    k = keypoints[i]
    v = k.get("v")
    if v is None or v == 0:
        return None
    return (float(k["x"]), float(k["y"]))


def _lerp(p0: _Point, p1: _Point, t: float) -> _Point:
    return (p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1]))


def _centroid(*pts: Optional[_Point]) -> Optional[_Point]:
    valid = [p for p in pts if p is not None]
    if not valid:
        return None
    return (sum(p[0] for p in valid) / len(valid),
            sum(p[1] for p in valid) / len(valid))


def derive_tool_grasp(
    tool_name: Optional[str],
    keypoints: List[Dict[str, Any]],
) -> Optional[Dict[str, Any]]:
    """Compute grasp pixel + orientation vector for a tool.

    Returns None when the tool name is unrecognized or the required
    keypoints are not visible. The caller (vision_node) treats None as
    "fall back to bbox center".

    All output is in image (pixel) coordinates — vision_node unprojects
    these to camera 3D using the same depth lookup it does for bbox
    centers.
    """
    name = (tool_name or "").lower()
    k0 = _kpt(keypoints, 0)
    k1 = _kpt(keypoints, 1)
    k2 = _kpt(keypoints, 2)
    k3 = _kpt(keypoints, 3)

    grasp: Optional[_Point] = None
    start: Optional[_Point] = None
    end: Optional[_Point] = None

    if name == "hammer":
        if not (k0 and k1 and k2 and k3):
            return None
        grasp = _lerp(k0, k1, HAMMER_GRIP_RATIO)
        start, end = k0, _centroid(k2, k3)
    elif name == "monkey":
        if not (k0 and k1 and k2 and k3):
            return None
        jaw = _centroid(k1, k2, k3)
        grasp = _lerp(k0, jaw, MONKEY_GRIP_RATIO)
        start, end = k0, jaw
    elif name == "plier":
        if not (k2 and k3):
            return None
        grasp = k2
        start, end = k2, k3
    elif name == "driver":
        if not (k0 and k1):
            return None
        grasp = _lerp(k0, k1, DRIVER_GRIP_RATIO)
        start, end = k0, k1
    elif name == "box_end":
        if not (k0 and k1):
            return None
        grasp = _lerp(k0, k1, BOX_END_GRIP_RATIO)
        start, end = k0, k1
    else:
        return None

    if grasp is None or start is None or end is None:
        return None

    image_orientation_deg = math.degrees(math.atan2(end[1] - start[1], end[0] - start[0]))
    return {
        "grasp_pixel":           {"x": float(grasp[0]), "y": float(grasp[1])},
        "direction_start_pixel": {"x": float(start[0]), "y": float(start[1])},
        "direction_end_pixel":   {"x": float(end[0]),   "y": float(end[1])},
        "image_orientation_deg": round(image_orientation_deg, 2),
    }
