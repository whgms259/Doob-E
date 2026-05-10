"""Detection label parsing — verbatim from ``robot_web/server.py`` lines 80-275.

Two label schemas are supported:

- **sungyu_compound** ``<C>_<S>_<T>`` — colour/shape/type code triple
  (e.g. ``R_T_N`` = red triangle nut, ``B_H_N`` = blue hexagon nut, ``Z`` shape
  means "no shape — bolt"). Optional leading numeric prefix like ``01_R_R_N``
  is stripped before parsing.
- **sungyu_tool** — single tool name (``HAMMER``, ``BOX-END``, ``MONKEY``,
  ``PLIERS``, ``DRIVER``).
- **text** fallback — free text run through the alias dicts in
  ``common.object_selector`` (handles English + Korean aliases).

Special tokens: ``HAND`` and ``BACKGROUND`` are filtered out (returned as
``ignored=True``).

Pure functions — no rclpy / numpy dependency, fully unit-testable.
"""
from __future__ import annotations

import os
from typing import Any, Dict, Optional

from common.object_selector import (
    CATEGORY_ALIASES,
    COLOR_ALIASES,
    SHAPE_ALIASES,
)


# ---------------------------------------------------------------------------
# Code maps — sungyu schema (server.py:80-94 verbatim)
# ---------------------------------------------------------------------------

SUNGYU_COLOR_CODES = {"R": "red", "B": "blue", "G": "green", "Y": "yellow"}
SUNGYU_SHAPE_CODES = {
    "T": "triangle",
    "R": "square",
    "H": "hexagon",
    "C": "cross",
    "Z": None,            # bolt sentinel — no meaningful shape
}
SUNGYU_TYPE_CODES = {"N": "nut", "B": "bolt", "T": "tool"}
SUNGYU_TOOL_NAMES = {
    "HAMMER":   "hammer",
    "BOX-END":  "box_end",
    "BOXEND":   "box_end",
    "BOX_END":  "box_end",
    "PLIERS":   "plier",
    "PLIER":    "plier",
    "DRIVER":   "driver",
    "MONKEY":   "monkey",
}


# ---------------------------------------------------------------------------
# Configuration — read once at import. Override via env or parameter.
# ---------------------------------------------------------------------------

DEFAULT_LABEL_SCHEMA = os.environ.get("ROBOT_YOLO_LABEL_SCHEMA", "auto").lower()


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

def parse_detection_label(label: Optional[str], label_schema: Optional[str] = None) -> Dict[str, Any]:
    """Parse one YOLO class label into a normalized object descriptor.

    Returns a dict shaped like::

        {
          "ignored": bool,
          "class_name": <raw label>,
          "category": "bolt" | "nut" | "tool" | "unknown",
          "color": str | None,
          "shape": str | None,
          "name": str | None,        # human-readable, also used as 'name' for tools
          "label_schema": "sungyu_compound" | "sungyu_tool" | "text",
        }

    When ``ignored=True``, only ``class_name`` is meaningful — the caller
    should drop this detection entirely.
    """
    schema = (label_schema or DEFAULT_LABEL_SCHEMA).lower()
    raw_label = str(label or "").strip()
    if not raw_label:
        return {"ignored": True, "class_name": raw_label}

    upper_label = raw_label.upper()

    # Strip leading numeric prefix like "01_" from "01_R_R_N"
    stripped = upper_label
    if "_" in upper_label:
        head, tail = upper_label.split("_", 1)
        if head.isdigit():
            stripped = tail

    if stripped == "HAND":
        # HAND는 vision objects에서 제외(ignored)하되, hand_detected 플래그를 분리해
        # vision_node가 /robot/safety publish에 활용 (예외처리 #A).
        return {"ignored": True, "is_hand": True, "class_name": raw_label}
    if stripped == "BACKGROUND":
        return {"ignored": True, "class_name": raw_label}

    # ---- sungyu_tool ----------------------------------------------------
    if stripped in SUNGYU_TOOL_NAMES:
        tool_name = SUNGYU_TOOL_NAMES[stripped]
        return {
            "ignored": False,
            "class_name": raw_label,
            "category": "tool",
            "color": None,
            "shape": None,
            "name": tool_name,
            "label_schema": "sungyu_tool",
        }

    # ---- sungyu_compound (C_S_T) ---------------------------------------
    code_parts = stripped.split("_")
    if len(code_parts) == 3:
        color = SUNGYU_COLOR_CODES.get(code_parts[0])
        shape_key = code_parts[1]
        category = SUNGYU_TYPE_CODES.get(code_parts[2])
        shape_known = shape_key in SUNGYU_SHAPE_CODES
        shape = SUNGYU_SHAPE_CODES.get(shape_key) if shape_known else None
        if color and category and shape_known:
            display_parts = [v for v in [color, shape, category] if v]
            return {
                "ignored": False,
                "class_name": raw_label,
                "category": category,
                "color": color,
                "shape": shape,
                "name": " ".join(display_parts),
                "label_schema": "sungyu_compound",
            }
        # In strict sungyu_nut mode, malformed codes are dropped entirely;
        # any other mode falls through to text parsing.
        if schema == "sungyu_nut":
            return {"ignored": True, "class_name": raw_label}

    # ---- text fallback (English + Korean aliases) -----------------------
    text = raw_label.lower().replace("_", " ").replace("-", " ")
    color = None
    shape = None
    category = None
    for color_name, aliases in COLOR_ALIASES.items():
        if any(alias in text for alias in aliases):
            color = color_name
            break
    for shape_name, aliases in SHAPE_ALIASES.items():
        if any(alias in text for alias in aliases):
            shape = shape_name
            break
    for category_name, aliases in CATEGORY_ALIASES.items():
        if any(alias in text for alias in aliases):
            category = category_name
            break

    tokens = text.split()
    if not category and tokens:
        category = tokens[-1]

    return {
        "ignored": False,
        "class_name": raw_label,
        "category": category or "unknown",
        "color": color,
        "shape": shape,
        "name": raw_label,
        "label_schema": "text",
    }


def split_detection_label(label: Optional[str]) -> "tuple[Optional[str], Optional[str]]":
    """Convenience wrapper — returns ``(color, category)`` from the label."""
    parsed = parse_detection_label(label)
    return parsed.get("color"), parsed.get("category")


def make_detection_id(
    color: Optional[str],
    category: Optional[str],
    index: int,
    shape: Optional[str] = None,
    name: Optional[str] = None,
) -> str:
    """Build a stable, human-readable id for a detection (e.g. ``red_hexagon_bolt_001``)."""
    if category == "tool" and name:
        prefix = f"tool_{str(name).lower().replace(' ', '_')}"
    else:
        parts = [value for value in [color, shape, category] if value]
        prefix = "_".join(parts) if parts else "object"
    return f"{prefix}_{index:03d}"
