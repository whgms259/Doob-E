"""Vision-history stabilization for sort tasks.

Verbatim from ``robot_web/server.py:104-107, 631-796``. Sort tasks are
sensitive to single-frame YOLO noise — one bad frame and the wrong object
gets picked. This module:

  1. Buffers recent vision snapshots (≤ ``VISION_HISTORY_SECONDS`` /
     ``VISION_HISTORY_MAX``)
  2. On demand, merges the buffer per-object using a coarse spatial bucket
     ``stable_object_key`` — only objects appearing in
     ``≥ VISION_STABLE_RATIO * total_frames`` (with a floor of
     ``VISION_STABLE_MIN_FRAMES``) survive
  3. Replaces each surviving object's pixel/depth/coords with the *median*
     across its observed frames — robust to single-frame jitter

The buffer + lock live as module state so a single ``VisionHistory`` instance
in the node owns it. (Pure helpers below are stateless and unit-testable.)
"""
from __future__ import annotations

import json
import os
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from common.object_selector import (
    object_is_excluded,
    object_matches_selector,
    parse_selector,
)


# ---------------------------------------------------------------------------
# Stabilization parameters — same env knobs as server.py
# ---------------------------------------------------------------------------

VISION_HISTORY_SECONDS = float(os.environ.get("ROBOT_VISION_HISTORY_SECONDS", "2.5"))
VISION_HISTORY_MAX = int(os.environ.get("ROBOT_VISION_HISTORY_MAX", "40"))
VISION_STABLE_RATIO = float(os.environ.get("ROBOT_VISION_STABLE_RATIO", "0.5"))
VISION_STABLE_MIN_FRAMES = int(os.environ.get("ROBOT_VISION_STABLE_MIN_FRAMES", "2"))


# ---------------------------------------------------------------------------
# Pure helpers
# ---------------------------------------------------------------------------

def stable_object_key(obj: Dict[str, Any]) -> Tuple[Any, ...]:
    """Bucketed key for cross-frame matching.

    Pixels are bucketed into 80px tiles so an object that drifts a few pixels
    between frames still maps to the same key.
    """
    bbox = obj.get("bbox") or {}
    pixel = obj.get("pixel") or {}
    cx = bbox.get("cx", pixel.get("x"))
    cy = bbox.get("cy", pixel.get("y"))
    bucket_x = int(float(cx) // 80) if cx is not None else 0
    bucket_y = int(float(cy) // 80) if cy is not None else 0
    return (
        obj.get("category"),
        obj.get("color"),
        obj.get("shape"),
        obj.get("name") or obj.get("class_name"),
        bucket_x,
        bucket_y,
    )


def object_confidence(obj: Dict[str, Any]) -> float:
    try:
        return float(obj.get("confidence") or 0.0)
    except (TypeError, ValueError):
        return 0.0


def median(values) -> Optional[float]:
    """Median of a numeric iterable, ignoring None / non-numeric. None on empty."""
    cleaned: List[float] = []
    for v in values:
        if v is None:
            continue
        try:
            cleaned.append(float(v))
        except (TypeError, ValueError):
            continue
    if not cleaned:
        return None
    cleaned.sort()
    n = len(cleaned)
    mid = n // 2
    return cleaned[mid] if n % 2 else 0.5 * (cleaned[mid - 1] + cleaned[mid])


def apply_median_position(obj: Dict[str, Any], frames: List[Dict[str, Any]]) -> None:
    """Replace ``obj``'s position fields (bbox.cx/cy, pixel.x/y, depth_mm,
    coordinates[]) with the median over ``frames``. In-place mutation.
    """
    bbox = obj.get("bbox")
    if isinstance(bbox, dict):
        for field in ("cx", "cy"):
            m = median([(f.get("bbox") or {}).get(field) for f in frames])
            if m is not None:
                bbox[field] = m
    pixel = obj.get("pixel")
    if isinstance(pixel, dict):
        for field in ("x", "y"):
            m = median([(f.get("pixel") or {}).get(field) for f in frames])
            if m is not None:
                pixel[field] = m
    m = median([f.get("depth_mm") for f in frames])
    if m is not None:
        obj["depth_mm"] = m
    coords = obj.get("coordinates")
    if isinstance(coords, (list, tuple)) and coords:
        median_coords = list(coords)
        for i in range(len(coords)):
            vals = []
            for f in frames:
                fc = f.get("coordinates")
                if isinstance(fc, (list, tuple)) and len(fc) > i:
                    vals.append(fc[i])
            m = median(vals)
            if m is not None:
                median_coords[i] = m
        obj["coordinates"] = median_coords


# ---------------------------------------------------------------------------
# Vision history buffer (encapsulates the global VISION_HISTORY in server.py)
# ---------------------------------------------------------------------------

class VisionHistory:
    """Thread-safe ring buffer of recent vision payloads."""

    def __init__(
        self,
        retention_seconds: float = VISION_HISTORY_SECONDS,
        max_frames: int = VISION_HISTORY_MAX,
    ) -> None:
        self.retention_seconds = retention_seconds
        self.max_frames = max_frames
        self._lock = threading.Lock()
        self._frames: List[Tuple[float, Dict[str, Any]]] = []

    def remember(self, vision: Dict[str, Any]) -> None:
        """Snapshot ``vision`` (deep-copy) and trim by age + cap."""
        snapshot = json.loads(json.dumps(vision or {}, ensure_ascii=False))
        now = time.time()
        with self._lock:
            self._frames.append((now, snapshot))
            cutoff = now - self.retention_seconds
            while self._frames and (
                self._frames[0][0] < cutoff or len(self._frames) > self.max_frames
            ):
                self._frames.pop(0)

    def recent(self) -> List[Dict[str, Any]]:
        now = time.time()
        cutoff = now - self.retention_seconds
        with self._lock:
            return [
                json.loads(json.dumps(snap, ensure_ascii=False))
                for ts, snap in self._frames
                if ts >= cutoff
            ]

    def clear(self) -> None:
        with self._lock:
            self._frames.clear()


# ---------------------------------------------------------------------------
# Stable sort vision builder
# ---------------------------------------------------------------------------

def _now_iso() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def make_stable_sort_vision(
    command: Dict[str, Any],
    vision: Dict[str, Any],
    snapshots: Optional[List[Dict[str, Any]]] = None,
    *,
    history_seconds: float = VISION_HISTORY_SECONDS,
    stable_ratio: float = VISION_STABLE_RATIO,
    min_frames: int = VISION_STABLE_MIN_FRAMES,
) -> Dict[str, Any]:
    """Combine recent ``snapshots`` into a single stabilized vision dict.

    Falls back to ``[vision]`` when the buffer is empty (so first-frame sort
    still works). Only objects matching ``command.targets`` and not in
    ``command.exclude`` are considered.
    """
    if snapshots is None or not snapshots:
        snapshots = [vision]

    total_frames = len(snapshots)
    raw_targets = command.get("targets") or []
    target_selectors = [parse_selector(t) for t in raw_targets]
    target_selectors = [s for s in target_selectors if s]

    def _has_keypoints(o: Dict[str, Any]) -> bool:
        """도구 객체가 keypoint_direction을 가졌는지 (3D 여부 무관 — image_pixel·image_orientation만
        있어도 image-fallback 경로에서 사용 가능하므로 우선순위 부여)."""
        kp = o.get("keypoint_direction") or {}
        return bool(kp.get("start_pixel") and kp.get("end_pixel"))

    merged: Dict[Tuple[Any, ...], Dict[str, Any]] = {}
    for snapshot in snapshots:
        for obj in (snapshot.get("objects") or []):
            if target_selectors and not any(object_matches_selector(obj, sel) for sel in target_selectors):
                continue
            if object_is_excluded(obj, command.get("exclude")):
                continue
            key = stable_object_key(obj)
            current = merged.get(key)
            if current is None:
                merged[key] = {
                    "best": obj,
                    "best_confidence": object_confidence(obj),
                    "frames": [obj],
                }
                continue
            current["frames"].append(obj)
            confidence = object_confidence(obj)
            # best 선택 정책 (도구 정렬 시 keypoint 데이터 보존이 핵심):
            #   1. 현재 best가 keypoint 없고 새 obj가 keypoint 있으면 → 무조건 갱신
            #   2. 둘 다 keypoint 있거나 둘 다 없으면 → confidence 비교
            #   3. 현재 best가 keypoint 있고 새 obj가 keypoint 없으면 → 갱신 안 함
            new_has_kp = _has_keypoints(obj)
            cur_has_kp = _has_keypoints(current["best"])
            if new_has_kp and not cur_has_kp:
                current["best"] = obj
                current["best_confidence"] = confidence
            elif new_has_kp == cur_has_kp and confidence >= current["best_confidence"]:
                current["best"] = obj
                current["best_confidence"] = confidence

    if total_frames >= min_frames:
        min_required = max(min_frames, int(round(total_frames * stable_ratio)))
    else:
        min_required = 1

    objects: List[Dict[str, Any]] = []
    dropped = 0
    for item in merged.values():
        seen = len(item["frames"])
        if seen < min_required:
            dropped += 1
            continue
        obj = json.loads(json.dumps(item["best"], ensure_ascii=False))
        apply_median_position(obj, item["frames"])
        obj["stable_seen_count"] = seen
        obj["stable_total_frames"] = total_frames
        objects.append(obj)

    objects.sort(key=lambda obj: (
        str(obj.get("category") or ""),
        str(obj.get("color") or ""),
        str(obj.get("shape") or ""),
        str(obj.get("id") or ""),
    ))

    return {
        **vision,
        "objects": objects,
        "total_count": len(objects),
        "snapshot": {
            "timestamp": _now_iso(),
            "source": "recent_vision_history",
            "history_seconds": history_seconds,
            "history_frames": total_frames,
            "object_count": len(objects),
            "min_required_frames": min_required,
            "stable_ratio": stable_ratio,
            "dropped_unstable": dropped,
            "frozen": True,
        },
    }
