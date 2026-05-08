"""Command × vision matching primitives.

Verbatim from ``robot_web/server.py:285-451``. Pure functions — no rclpy /
numpy dependency. Reuses ``common.object_selector`` for ``parse_selector``,
``object_matches_selector``, ``object_is_excluded`` (Phase 0 토대).
"""
from __future__ import annotations

from typing import Any, Dict, List, Optional, Set

from common.object_selector import (
    CATEGORY_ALIASES,
    COLOR_ALIASES,
    SHAPE_ALIASES,
    object_is_excluded,
)


# ---------------------------------------------------------------------------
# Vocabularies — verbatim from server.py:102-103
# ---------------------------------------------------------------------------

PICK_KEYWORDS = ["pick", "grab", "잡", "집", "들어", "가져"]
SORT_KEYWORDS = ["sort", "arrange", "organize", "정리", "분류", "치워"]


# ---------------------------------------------------------------------------
# Text normalization
# ---------------------------------------------------------------------------

def command_text(command: Dict[str, Any]) -> str:
    """Concatenate every text-bearing field of a command dict into one
    lowercased searchable string. Used by intent inference and exclusion text checks.
    """
    pieces = [
        command.get("raw_text", ""),
        command.get("transcript", ""),
        command.get("action", ""),
        command.get("primary_criteria", ""),
    ]
    for key in ("target", "object", "label", "name", "category", "color", "shape"):
        if command.get(key):
            pieces.append(str(command.get(key)).replace("_", " "))
    for target in command.get("targets") or []:
        pieces.append(str(target).replace("_", " "))
    for exclude in command.get("exclude") or []:
        pieces.append(str(exclude).replace("_", " "))
    return " ".join(str(piece) for piece in pieces if piece).lower()


# ---------------------------------------------------------------------------
# Intent inference (color / category / shape sets requested by command)
# ---------------------------------------------------------------------------

def infer_requested_colors(command: Dict[str, Any]) -> Set[str]:
    text = command_text(command)
    explicit = command.get("color")
    colors = {explicit} if explicit else set()
    for color, aliases in COLOR_ALIASES.items():
        if any(alias in text for alias in aliases):
            colors.add(color)
    return {color for color in colors if color}


def infer_requested_categories(command: Dict[str, Any]) -> Set[str]:
    text = command_text(command)
    categories: Set[str] = set()
    explicit = command.get("category")
    if explicit:
        categories.add(str(explicit).lower())
    for target in command.get("targets") or []:
        target_text = str(target).lower().replace("_", " ")
        for category, aliases in CATEGORY_ALIASES.items():
            if category == target_text or any(alias in target_text for alias in aliases):
                categories.add(category)
    for category, aliases in CATEGORY_ALIASES.items():
        if any(alias in text for alias in aliases):
            categories.add(category)
    if "part" in text or "부품" in text:
        categories.update(["bolt", "nut"])
    return categories


def infer_requested_shapes(command: Dict[str, Any]) -> Set[str]:
    text = command_text(command)
    explicit = command.get("shape")
    shapes = {str(explicit).lower()} if explicit else set()
    for shape, aliases in SHAPE_ALIASES.items():
        if any(alias in text for alias in aliases):
            shapes.add(shape)
    return {shape for shape in shapes if shape}


# ---------------------------------------------------------------------------
# Pick vs sort intent classification
# ---------------------------------------------------------------------------

def is_pick_command(command: Dict[str, Any]) -> bool:
    text = command_text(command)
    return command.get("action") in {"pick", "grab"} or any(kw in text for kw in PICK_KEYWORDS)


def is_sort_command(command: Dict[str, Any]) -> bool:
    text = command_text(command)
    return command.get("action") == "sort" or any(kw in text for kw in SORT_KEYWORDS)


# ---------------------------------------------------------------------------
# Single-pick target selection
# ---------------------------------------------------------------------------

def score_target_object(
    obj: Dict[str, Any],
    requested_colors: Set[str],
    requested_categories: Set[str],
    requested_shapes: Set[str],
) -> Optional[float]:
    """Score one vision object against requested constraints.

    Returns None if the object fails any *required* constraint (category present
    but mismatched, or color/shape requested and neither obj field nor obj name
    contains a matching token). Otherwise a higher number is a better match.
    """
    category = obj.get("category")
    color = obj.get("color")
    shape = obj.get("shape")
    name = str(obj.get("name") or "").lower()

    if requested_categories and category not in requested_categories:
        return None
    if requested_colors and color not in requested_colors and not any(c in name for c in requested_colors):
        return None
    if requested_shapes and shape is not None and shape not in requested_shapes \
            and not any(s in name for s in requested_shapes):
        return None

    score = 0.0
    if category in requested_categories:
        score += 10.0
    if color in requested_colors or any(c in name for c in requested_colors):
        score += 5.0
    if shape in requested_shapes or any(s in name for s in requested_shapes):
        score += 3.0
    try:
        score += float(obj.get("confidence") or 0.0)
    except (TypeError, ValueError):
        pass
    return score


def select_command_target(
    command: Dict[str, Any],
    vision: Dict[str, Any],
) -> Optional[Dict[str, Any]]:
    """Pick the best-scoring vision object that matches the command.

    Returns None when:
      - no objects in vision
      - no constraints inferred from command (defensive — refuses to pick anything)
      - all candidates excluded by ``command.exclude``
      - no candidate scores positive
    """
    objects: List[Dict[str, Any]] = vision.get("objects") or []
    if not objects:
        return None

    requested_colors = infer_requested_colors(command)
    requested_categories = infer_requested_categories(command)
    requested_shapes = infer_requested_shapes(command)
    if not requested_colors and not requested_categories and not requested_shapes:
        return None

    candidates = []
    for obj in objects:
        if object_is_excluded(obj, command.get("exclude")):
            continue
        score = score_target_object(obj, requested_colors, requested_categories, requested_shapes)
        if score is not None:
            candidates.append((score, obj))

    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0], reverse=True)
    return candidates[0][1]


def target_message(command: Dict[str, Any], target: Dict[str, Any]) -> str:
    """Human-readable summary of the chosen target — for /robot/status messages."""
    label = target.get("name") or " ".join(
        v for v in [target.get("color"), target.get("shape"), target.get("category")] if v
    )
    action = "집기 대상" if is_pick_command(command) else "작업 대상"
    confidence = target.get("confidence")
    confidence_text = f" (conf {float(confidence):.2f})" if isinstance(confidence, (int, float)) else ""
    return f"{label}을(를) {action}으로 선택했습니다.{confidence_text}"
