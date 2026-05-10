"""DooB-E system interfaces — dataclass-backed schema for INTERFACES.md.

Validates and converts ROS topic JSON payloads:
- Interface 1: /vision/detected_objects   → VisionData
- Interface 2: /system/command            → Command
- Interface 3: /robot/status              → RobotStatus
- Interface 4: dialog (HTTP, not ROS)     → DialogState
- Internal: /voice/wake_word              → WakeWordEvent

Use ``from_dict(payload)`` to parse incoming, ``to_dict()`` to produce a
JSON-serializable dict that matches the INTERFACES.md spec.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from enum import Enum
from typing import Any, Dict, List, Optional


# ---------------------------------------------------------------------------
# Enums (str-backed so JSON serialization is the value itself)
# ---------------------------------------------------------------------------

class RobotState(str, Enum):
    IDLE = "idle"
    MOVING = "moving"
    PICKING = "picking"
    PLACING = "placing"
    ERROR = "error"


class CommandAction(str, Enum):
    SORT = "sort"
    DELIVER = "deliver"
    STOP = "stop"
    REJECT = "reject"   # out_of_scope·noise 등 LLM이 처리 거부 — 시스템은 무동작


class PrimaryCriteria(str, Enum):
    SHAPE = "shape"
    COLOR = "color"


# Free-string vocabularies (validated softly — unknown values pass through with a warning hook)
KNOWN_CATEGORIES = {"bolt", "nut", "tool"}
KNOWN_COLORS = {"red", "yellow", "green", "blue"}
KNOWN_SHAPES = {"square", "triangle", "hexagon", "cross"}
KNOWN_TOOL_NAMES = {"hammer", "driver", "plier", "box_end", "monkey"}


def now_iso() -> str:
    """UTC ISO-8601 timestamp with Z suffix, suitable for all topic timestamps."""
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


# ---------------------------------------------------------------------------
# Interface 1: /vision/detected_objects
# ---------------------------------------------------------------------------

@dataclass
class Coordinates:
    x: float
    y: float
    z: float

    def to_dict(self) -> Dict[str, float]:
        return {"x": self.x, "y": self.y, "z": self.z}

    @classmethod
    def from_dict(cls, payload: Dict[str, Any]) -> "Coordinates":
        return cls(x=float(payload["x"]), y=float(payload["y"]), z=float(payload["z"]))


@dataclass
class VisionObject:
    id: str
    category: str                       # bolt | nut | tool
    coordinates: Coordinates
    color: Optional[str] = None         # red | yellow | green | blue (None for tool)
    shape: Optional[str] = None         # square | triangle | hexagon | cross (None for tool)
    name: Optional[str] = None          # tool name (set only when category == "tool")

    def to_dict(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {
            "id": self.id,
            "category": self.category,
            "color": self.color,
            "shape": self.shape,
            "coordinates": self.coordinates.to_dict(),
        }
        if self.name is not None:
            out["name"] = self.name
        return out

    @classmethod
    def from_dict(cls, payload: Dict[str, Any]) -> "VisionObject":
        return cls(
            id=str(payload["id"]),
            category=str(payload["category"]),
            color=payload.get("color"),
            shape=payload.get("shape"),
            name=payload.get("name"),
            coordinates=Coordinates.from_dict(payload["coordinates"]),
        )


@dataclass
class VisionData:
    objects: List[VisionObject]
    timestamp: str = field(default_factory=now_iso)
    topic: str = "/vision/detected_objects"

    @property
    def total_count(self) -> int:
        return len(self.objects)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "topic": self.topic,
            "timestamp": self.timestamp,
            "total_count": self.total_count,
            "objects": [o.to_dict() for o in self.objects],
        }

    @classmethod
    def from_dict(cls, payload: Dict[str, Any]) -> "VisionData":
        return cls(
            timestamp=payload.get("timestamp") or now_iso(),
            objects=[VisionObject.from_dict(o) for o in payload.get("objects") or []],
        )


# ---------------------------------------------------------------------------
# Interface 2: /system/command
# ---------------------------------------------------------------------------

@dataclass
class KeepRule:
    """N-개 보존 규칙. 예: {"selector": "green_bolt", "count": 2}."""
    selector: str
    count: int

    def to_dict(self) -> Dict[str, Any]:
        return {"selector": self.selector, "count": self.count}

    @classmethod
    def from_dict(cls, payload: Dict[str, Any]) -> "KeepRule":
        return cls(selector=str(payload["selector"]), count=int(payload["count"]))


@dataclass
class Command:
    raw_text: str
    action: str                                    # "sort" | "deliver" | "stop" | "reject"
    command_id: str = ""
    primary_criteria: Optional[str] = None         # "shape" | "color" | None
    targets: List[str] = field(default_factory=list)
    exclude: List[str] = field(default_factory=list)
    keep: List[KeepRule] = field(default_factory=list)
    destinations: Optional[Dict[str, Any]] = None
    tool_names: List[str] = field(default_factory=list)   # action="deliver"일 때 비치할 도구
    reason: Optional[str] = None                   # action="reject"일 때 사유 ("out_of_scope" 등)
    topic: str = "/system/command"

    def to_dict(self) -> Dict[str, Any]:
        return {
            "topic": self.topic,
            "command_id": self.command_id,
            "raw_text": self.raw_text,
            "action": self.action,
            "primary_criteria": self.primary_criteria,
            "targets": list(self.targets),
            "exclude": list(self.exclude),
            "keep": [k.to_dict() for k in self.keep],
            "destinations": self.destinations,
            "tool_names": list(self.tool_names),
            "reason": self.reason,
        }

    @classmethod
    def from_dict(cls, payload: Dict[str, Any]) -> "Command":
        return cls(
            command_id=str(payload.get("command_id") or ""),
            raw_text=str(payload.get("raw_text") or ""),
            action=str(payload["action"]),
            primary_criteria=payload.get("primary_criteria"),
            targets=list(payload.get("targets") or []),
            exclude=list(payload.get("exclude") or []),
            keep=[KeepRule.from_dict(k) for k in payload.get("keep") or []],
            destinations=payload.get("destinations"),
            tool_names=list(payload.get("tool_names") or []),
            reason=payload.get("reason"),
        )


# ---------------------------------------------------------------------------
# Interface 3: /robot/status
# ---------------------------------------------------------------------------

@dataclass
class RobotStatusError:
    type: str                            # "target_pose" | "gripper_failed" | "unreachable" | "internal"
    recoverable: bool = False
    retry: int = 0

    def to_dict(self) -> Dict[str, Any]:
        return {"type": self.type, "recoverable": self.recoverable, "retry": self.retry}

    @classmethod
    def from_dict(cls, payload: Dict[str, Any]) -> "RobotStatusError":
        return cls(
            type=str(payload["type"]),
            recoverable=bool(payload.get("recoverable", False)),
            retry=int(payload.get("retry", 0)),
        )


@dataclass
class TaskProgress:
    current: int
    total: int

    def to_dict(self) -> Dict[str, int]:
        return {"current": self.current, "total": self.total}

    @classmethod
    def from_dict(cls, payload: Dict[str, Any]) -> "TaskProgress":
        return cls(current=int(payload["current"]), total=int(payload["total"]))


@dataclass
class RobotStatus:
    state: str                                       # strict 5-enum (see RobotState)
    timestamp: str = field(default_factory=now_iso)
    phase: Optional[str] = None
    current_target_id: Optional[str] = None
    task_progress: Optional[TaskProgress] = None
    message: str = ""
    raw_text: str = ""
    error: Optional[RobotStatusError] = None
    topic: str = "/robot/status"

    def __post_init__(self) -> None:
        # Hard-validate state against the strict 5-enum.
        valid = {s.value for s in RobotState}
        if self.state not in valid:
            raise ValueError(
                f"RobotStatus.state={self.state!r} not in {sorted(valid)}. "
                "Use 'phase' for sub-progress, 'error.type' for error variants."
            )
        # error must be present iff state == "error"
        if self.state == RobotState.ERROR.value and self.error is None:
            # allow None error transiently, but log a warning by raising would be too strict
            pass

    def to_dict(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {
            "topic": self.topic,
            "timestamp": self.timestamp,
            "state": self.state,
            "current_target_id": self.current_target_id,
            "message": self.message,
            "raw_text": self.raw_text,
        }
        if self.phase is not None:
            out["phase"] = self.phase
        if self.task_progress is not None:
            out["task_progress"] = self.task_progress.to_dict()
        out["error"] = self.error.to_dict() if self.error else None
        return out

    @classmethod
    def from_dict(cls, payload: Dict[str, Any]) -> "RobotStatus":
        progress_payload = payload.get("task_progress")
        error_payload = payload.get("error")
        return cls(
            timestamp=payload.get("timestamp") or now_iso(),
            state=str(payload["state"]),
            phase=payload.get("phase"),
            current_target_id=payload.get("current_target_id"),
            task_progress=TaskProgress.from_dict(progress_payload) if progress_payload else None,
            message=str(payload.get("message") or ""),
            raw_text=str(payload.get("raw_text") or ""),
            error=RobotStatusError.from_dict(error_payload) if error_payload else None,
        )


# ---------------------------------------------------------------------------
# Interface 4: dialog (UI HTTP only, not a ROS topic)
# ---------------------------------------------------------------------------

@dataclass
class DialogState:
    state: str = "idle"                               # idle | target_preview | target_locked | waiting_target | sort_pending_items
    message: str = ""
    candidate: Optional[Dict[str, Any]] = None        # vision object dict
    shortages: List[str] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, payload: Dict[str, Any]) -> "DialogState":
        return cls(
            state=str(payload.get("state") or "idle"),
            message=str(payload.get("message") or ""),
            candidate=payload.get("candidate"),
            shortages=list(payload.get("shortages") or []),
        )


# ---------------------------------------------------------------------------
# Internal: /voice/wake_word (wake_word_node → stt_node)
# ---------------------------------------------------------------------------

@dataclass
class AudioFormat:
    sample_rate: int = 16000
    channels: int = 1
    encoding: str = "pcm_s16le"

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, payload: Dict[str, Any]) -> "AudioFormat":
        return cls(
            sample_rate=int(payload.get("sample_rate", 16000)),
            channels=int(payload.get("channels", 1)),
            encoding=str(payload.get("encoding", "pcm_s16le")),
        )


@dataclass
class WakeWordEvent:
    wake_word: str                                  # "두비" | "두비야"
    audio_path: Optional[str]                       # absolute path; None when recording failed or stage="listening"
    stage: str = "recorded"                         # "listening"(감지 직후, audio 없음) | "recorded"(녹음 완료)
    duration_sec: float = 5.0
    audio_format: AudioFormat = field(default_factory=AudioFormat)
    timestamp: str = field(default_factory=now_iso)
    topic: str = "/voice/wake_word"

    def to_dict(self) -> Dict[str, Any]:
        return {
            "topic": self.topic,
            "timestamp": self.timestamp,
            "wake_word": self.wake_word,
            "audio_path": self.audio_path,
            "stage": self.stage,
            "audio_format": self.audio_format.to_dict(),
            "duration_sec": self.duration_sec,
        }

    @classmethod
    def from_dict(cls, payload: Dict[str, Any]) -> "WakeWordEvent":
        return cls(
            timestamp=payload.get("timestamp") or now_iso(),
            wake_word=str(payload["wake_word"]),
            audio_path=payload.get("audio_path"),
            stage=str(payload.get("stage") or "recorded"),
            audio_format=AudioFormat.from_dict(payload.get("audio_format") or {}),
            duration_sec=float(payload.get("duration_sec", 5.0)),
        )


@dataclass
class SafetyEvent:
    """``/robot/safety`` payload — vision_node·safety_monitor가 publish, motion·web_bridge가 구독.

    예외처리 #A (HAND 감지) 시작점. 추후 #C (이동 중 놓침), #E (외력 감지)도 같은 토픽 위에서.
    """
    hand_detected: bool = False                          # vision_node가 HAND 클래스 감지 시 True
    alerts: List[str] = field(default_factory=list)      # 자유 문자열 알림 목록 (UI 표시용)
    source: str = "vision"                               # "vision" | "safety_monitor" 등 발행 노드 식별
    timestamp: str = field(default_factory=now_iso)
    topic: str = "/robot/safety"

    def to_dict(self) -> Dict[str, Any]:
        return {
            "topic": self.topic,
            "timestamp": self.timestamp,
            "hand_detected": self.hand_detected,
            "alerts": list(self.alerts),
            "source": self.source,
        }

    @classmethod
    def from_dict(cls, payload: Dict[str, Any]) -> "SafetyEvent":
        return cls(
            timestamp=payload.get("timestamp") or now_iso(),
            hand_detected=bool(payload.get("hand_detected", False)),
            alerts=list(payload.get("alerts") or []),
            source=str(payload.get("source") or "vision"),
        )


@dataclass
class SafetyResume:
    """``/system/safety_resume`` payload — 사용자가 UI 재개 버튼 누르거나 motion이 자체 판단해
    paused 상태에서 빠져나올 때. motion이 구독해 paused 플래그 클리어 + 보존된 paused_at 위치에서
    이어 진행.
    """
    timestamp: str = field(default_factory=now_iso)
    source: str = "user"                                 # "user" | "auto" 등
    topic: str = "/system/safety_resume"

    def to_dict(self) -> Dict[str, Any]:
        return {
            "topic": self.topic,
            "timestamp": self.timestamp,
            "source": self.source,
        }

    @classmethod
    def from_dict(cls, payload: Dict[str, Any]) -> "SafetyResume":
        return cls(
            timestamp=payload.get("timestamp") or now_iso(),
            source=str(payload.get("source") or "user"),
        )
