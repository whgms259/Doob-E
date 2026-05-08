"""``keep`` rule application.

Verbatim from ``robot_web/server.py:798-852``. The ``Command.keep`` field
(see INTERFACES.md §2) requests "leave N of these aside, sort the rest".
This module:

  - Picks ``count`` matches per rule, preferring previously-locked ids
    (so the kept set is stable across vision ticks) then highest confidence
  - Reports ``shortages`` (deficit) when the requested count cannot be met
  - Splits the stable vision into ``kept_objects`` (preserved) and
    ``sortable_objects`` (eligible for the sort task)
"""
from __future__ import annotations

from typing import Any, Dict, Iterable, List, Optional

from common.object_selector import object_matches_selector, parse_selector

from .vision_history import object_confidence


def apply_keep_selection(
    stable_vision: Dict[str, Any],
    command: Dict[str, Any],
    locked_kept_ids: Optional[Iterable[str]] = None,
) -> Dict[str, Any]:
    """Apply ``command.keep`` rules to ``stable_vision``'s objects.

    Returns a dict with:
      - ``kept_objects``: list[obj]   — held back (not sorted)
      - ``sortable_objects``: list[obj] — to be passed to ``make_sort_task``
      - ``shortages``: list[{selector, required, matched, deficit}]
      - ``kept_ids``: list[str]       — for the next call's ``locked_kept_ids``
    """
    keep_rules = command.get("keep") or []
    objects: List[Dict[str, Any]] = stable_vision.get("objects") or []

    if not keep_rules:
        return {
            "kept_objects": [],
            "sortable_objects": list(objects),
            "shortages": [],
            "kept_ids": [],
        }

    locked = set(locked_kept_ids or [])
    kept_ids: set = set()
    kept_objects: List[Dict[str, Any]] = []
    shortages: List[Dict[str, Any]] = []

    for rule in keep_rules:
        if not isinstance(rule, dict):
            continue
        selector_text = rule.get("selector")
        try:
            count = int(rule.get("count", 0))
        except (TypeError, ValueError):
            count = 0
        if not selector_text or count <= 0:
            continue

        sel = parse_selector(selector_text)
        if not sel:
            continue

        matches = [o for o in objects if object_matches_selector(o, sel)]
        locked_matches = [o for o in matches if o.get("id") in locked]
        unlocked = [o for o in matches if o.get("id") not in locked]
        unlocked.sort(key=lambda o: object_confidence(o), reverse=True)
        ordered = locked_matches + unlocked
        chosen = ordered[:count]

        for obj in chosen:
            kept_ids.add(obj.get("id"))
            kept_objects.append(obj)

        if len(matches) < count:
            shortages.append({
                "selector": selector_text,
                "required": count,
                "matched": len(matches),
                "deficit": count - len(matches),
            })

    sortable = [o for o in objects if o.get("id") not in kept_ids]
    return {
        "kept_objects": kept_objects,
        "sortable_objects": sortable,
        "shortages": shortages,
        "kept_ids": list(kept_ids),
    }


def format_shortage_message(shortages: List[Dict[str, Any]]) -> str:
    """Human-readable summary of shortages — for UI / dialog dispatch."""
    if not shortages:
        return ""
    parts = []
    for s in shortages:
        sel = s.get("selector", "?")
        deficit = s.get("deficit", 0)
        parts.append(f"{sel} {deficit}개 부족")
    return " · ".join(parts) + " — 추가 후 자동 시작"
