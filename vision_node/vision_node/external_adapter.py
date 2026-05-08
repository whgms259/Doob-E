"""Adapter for *external* /vision/detected_objects payloads.

When another node (e.g. sungyu's standalone vision module) publishes
/vision/detected_objects, the schema may be looser than what server.py /
target_selector expects. This adapter back-fills:

  - Missing ``coordinate_frame`` / ``coordinate_unit`` from defaults
  - Missing ``id`` (synthesized from color + shape + category + name)
  - Missing ``category``/``color``/``shape``/``name`` from the class label
  - Missing ``total_count``

Verbatim from ``robot_web/server.py:1170-1198``. Pure functions.
"""
from __future__ import annotations

import os
from typing import Any, Dict

from .label_parser import make_detection_id, parse_detection_label


# ---------------------------------------------------------------------------
# Defaults — same env precedence as server.py
# ---------------------------------------------------------------------------

DEFAULT_FRAME = os.environ.get(
    "ROBOT_EXTERNAL_VISION_COORDINATE_FRAME",
    os.environ.get("ROBOT_VISION_COORDINATE_FRAME", "camera_depth_optical_frame"),
)
DEFAULT_UNIT = os.environ.get(
    "ROBOT_EXTERNAL_VISION_COORDINATE_UNIT",
    os.environ.get("ROBOT_VISION_COORDINATE_UNIT", "mm"),
).lower()


def normalize_external_vision_payload(
    payload: Dict[str, Any],
    *,
    default_frame: str = DEFAULT_FRAME,
    default_unit: str = DEFAULT_UNIT,
) -> Dict[str, Any]:
    """Return a normalized copy of ``payload`` with adapter fields filled in."""
    vision = dict(payload or {})
    frame = vision.get("coordinate_frame") or vision.get("frame_id") or default_frame
    unit = str(vision.get("coordinate_unit") or default_unit).lower()
    objects = []
    for index, raw_obj in enumerate(vision.get("objects") or []):
        obj = dict(raw_obj)
        parsed = parse_detection_label(
            obj.get("class_name") or obj.get("label") or obj.get("name") or ""
        )
        if not obj.get("category") and not parsed.get("ignored"):
            obj["category"] = parsed.get("category")
        if obj.get("color") is None and not parsed.get("ignored"):
            obj["color"] = parsed.get("color")
        if obj.get("shape") is None and not parsed.get("ignored"):
            obj["shape"] = parsed.get("shape")
        if not obj.get("name") and parsed.get("name"):
            obj["name"] = parsed.get("name")
        if not obj.get("id"):
            obj["id"] = make_detection_id(
                obj.get("color"),
                obj.get("category"),
                index + 1,
                obj.get("shape"),
                obj.get("name"),
            )
        obj.setdefault("coordinate_frame", frame)
        obj.setdefault("coordinate_unit", unit)
        objects.append(obj)

    vision["objects"] = objects
    vision["total_count"] = vision.get("total_count", len(objects))
    vision["coordinate_frame"] = frame
    vision["coordinate_unit"] = unit
    if "frame_id" not in vision:
        vision["frame_id"] = frame
    return vision
