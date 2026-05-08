"""Object matching for /system/command targets/exclude → vision objects.

Extracted from ``robot_web/server.py`` and ``robot_web/robot_sort_node.py``
(previously triplicated). Pure functions, no ROS dependency.

Design:
- ``parse_selector(entry)`` parses a label string like ``red_hexagon_bolt``,
  ``blue_nut``, ``tool_hammer`` into a dict of constraint keys.
- ``object_matches_selector(obj, selector)`` checks a vision object dict
  against the selector — only keys present in the selector are constrained.
- ``object_is_excluded(obj, exclude_list)`` is the convenience wrapper used
  by sort_node and target_selector_node to apply ``command.exclude``.

Alias-aware: server.py uses Korean aliases for free-text matching ("빨간"→"red").
We keep that behaviour here so a single function serves both cases.
"""
from __future__ import annotations

from typing import Any, Dict, Iterable, List, Optional


# ---------------------------------------------------------------------------
# Vocabularies — alias dicts kick in when input contains Korean keywords;
# canonical forms (red/blue/...) match unconditionally.
# ---------------------------------------------------------------------------

COLOR_ALIASES: Dict[str, List[str]] = {
    "red":    ["red", "빨간", "빨강", "빨간색", "붉은"],
    "blue":   ["blue", "파란", "파랑", "파란색"],
    "green":  ["green", "초록", "초록색", "녹색"],
    "yellow": ["yellow", "노란", "노랑", "노란색"],
}

SHAPE_ALIASES: Dict[str, List[str]] = {
    "triangle": ["triangle", "tri", "삼각", "삼각형"],
    "square":   ["square", "rectangle", "rect", "사각", "사각형", "네모"],
    "hexagon":  ["hexagon", "hex", "육각", "육각형"],
    "cross":    ["cross", "십자", "십자형"],
}

CATEGORY_ALIASES: Dict[str, List[str]] = {
    "bolt": ["bolt", "볼트"],
    "nut":  ["nut", "너트"],
    "tool": ["tool", "공구", "도구"],
}

KNOWN_COLORS = set(COLOR_ALIASES.keys())
KNOWN_SHAPES = set(SHAPE_ALIASES.keys())
KNOWN_CATEGORIES = set(CATEGORY_ALIASES.keys())


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

def parse_selector(entry: Optional[str]) -> Dict[str, str]:
    """Parse a selector string (``red_hexagon_bolt`` / ``tool_hammer`` / ``red``)
    into a dict of constraint keys (any subset of ``color``, ``shape``,
    ``category``, ``name``).

    Empty/None input returns an empty dict (matches nothing — see
    ``object_matches_selector``).

    Tool form: ``tool_<name>`` → ``{"category": "tool", "name": <name>}``.
    """
    if not entry:
        return {}
    text = str(entry).lower().strip().replace("-", "_").replace(" ", "_")
    if text.startswith("tool_") and len(text) > 5:
        return {"category": "tool", "name": text[5:]}

    selector: Dict[str, str] = {}
    for token in text.split("_"):
        for color, aliases in COLOR_ALIASES.items():
            if token == color or token in aliases:
                selector["color"] = color
        for shape, aliases in SHAPE_ALIASES.items():
            if token == shape or token in aliases:
                selector["shape"] = shape
        for category, aliases in CATEGORY_ALIASES.items():
            if token == category or token in aliases:
                selector["category"] = category
    return selector


def object_matches_selector(obj: Dict[str, Any], selector: Dict[str, str]) -> bool:
    """Return True iff ``obj`` matches every constraint present in ``selector``.

    Empty selector → False (refuses to match anything; callers must
    explicitly pass at least one constraint).

    Special case: when ``obj.shape`` is None (e.g. tool object) and the
    selector specifies a shape, that constraint is *skipped* rather than
    failing the match. This preserves prior behaviour where a tool selector
    like ``tool_hammer`` could legitimately match a tool obj that has no shape.
    """
    if not selector:
        return False
    if selector.get("name") and str(obj.get("name") or "").lower() != selector["name"]:
        return False
    for key in ("color", "shape", "category"):
        if not selector.get(key):
            continue
        obj_value = obj.get(key)
        if key == "shape" and obj_value is None:
            continue
        if obj_value != selector[key]:
            return False
    return True


def object_is_excluded(obj: Dict[str, Any], exclude_list: Optional[Iterable[str]]) -> bool:
    """True iff any entry in ``exclude_list`` matches ``obj``."""
    return any(
        object_matches_selector(obj, parse_selector(entry))
        for entry in (exclude_list or [])
    )


# ---------------------------------------------------------------------------
# Backwards-compatible aliases used by older code.
# Remove once sort_node / target_selector_node migrate to ``parse_selector``.
# ---------------------------------------------------------------------------

parse_object_selector = parse_selector
parse_exclude_entry = parse_selector
