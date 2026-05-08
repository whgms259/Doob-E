"""Unit tests for common.interfaces dataclasses."""
import json

import pytest

from common.interfaces import (
    AudioFormat,
    Command,
    Coordinates,
    DialogState,
    KeepRule,
    RobotState,
    RobotStatus,
    RobotStatusError,
    TaskProgress,
    VisionData,
    VisionObject,
    WakeWordEvent,
)


class TestVisionData:
    def test_roundtrip(self):
        data = VisionData(
            objects=[
                VisionObject(
                    id="obj_001", category="bolt", color="red", shape="hexagon",
                    coordinates=Coordinates(125.5, 340.2, 15.0),
                ),
                VisionObject(
                    id="obj_002", category="tool", name="wrench",
                    coordinates=Coordinates(400.1, 120.5, 20.0),
                ),
            ]
        )
        encoded = data.to_dict()
        # JSON roundtrip
        restored = VisionData.from_dict(json.loads(json.dumps(encoded)))
        assert restored.total_count == 2
        assert restored.objects[0].id == "obj_001"
        assert restored.objects[0].coordinates.x == 125.5
        assert restored.objects[1].name == "wrench"

    def test_total_count_auto(self):
        data = VisionData(objects=[])
        assert data.total_count == 0
        assert data.to_dict()["total_count"] == 0


class TestCommand:
    def test_keep_field_present(self):
        # README example with keep — Interface 2 새 확장
        cmd = Command.from_dict({
            "command_id": "cmd_a1b2",
            "raw_text": "초록 볼트 2개 남기고 정리",
            "action": "sort",
            "primary_criteria": None,
            "targets": ["bolt", "nut", "tool"],
            "exclude": [],
            "keep": [{"selector": "green_bolt", "count": 2}],
            "destinations": None,
        })
        assert cmd.action == "sort"
        assert len(cmd.keep) == 1
        assert cmd.keep[0].selector == "green_bolt"
        assert cmd.keep[0].count == 2

    def test_roundtrip_full(self):
        original = {
            "topic": "/system/command",
            "command_id": "cmd_test",
            "raw_text": "노랑 사각 너트 빼고 정리",
            "action": "sort",
            "primary_criteria": "shape",
            "targets": ["bolt", "nut"],
            "exclude": ["yellow_square_nut"],
            "keep": [],
            "destinations": {"square": "box_A"},
        }
        cmd = Command.from_dict(original)
        encoded = cmd.to_dict()
        assert encoded["exclude"] == ["yellow_square_nut"]
        assert encoded["targets"] == ["bolt", "nut"]
        assert encoded["destinations"] == {"square": "box_A"}


class TestRobotStatusEnumStrict:
    def test_valid_states(self):
        for state in ("idle", "moving", "picking", "placing", "error"):
            status = RobotStatus(state=state)
            assert status.state == state

    def test_invalid_state_rejected(self):
        # 통합팀의 기존 vocabulary는 모두 거부됨 — phase로 옮기라는 신호
        for bad in ("approach_pose_ready", "moving_approach", "picked",
                    "sort_item_done", "target_pose_error"):
            with pytest.raises(ValueError):
                RobotStatus(state=bad)

    def test_phase_optional(self):
        status = RobotStatus(state="moving", phase="approach_reached")
        d = status.to_dict()
        assert d["state"] == "moving"
        assert d["phase"] == "approach_reached"

    def test_error_payload(self):
        status = RobotStatus(
            state="error",
            error=RobotStatusError(type="target_pose", recoverable=False),
        )
        d = status.to_dict()
        assert d["state"] == "error"
        assert d["error"]["type"] == "target_pose"
        assert d["error"]["recoverable"] is False

    def test_task_progress(self):
        status = RobotStatus(
            state="moving",
            task_progress=TaskProgress(current=1, total=3),
        )
        d = status.to_dict()
        assert d["task_progress"] == {"current": 1, "total": 3}

    def test_enum_value_matches(self):
        # RobotState enum members serialize to their string values
        assert RobotState.IDLE.value == "idle"
        assert RobotState.ERROR.value == "error"


class TestDialogState:
    def test_roundtrip(self):
        d = DialogState(
            state="target_preview",
            message="어떻게 해드릴까요?",
            candidate={"id": "obj_001", "color": "red"},
        )
        restored = DialogState.from_dict(d.to_dict())
        assert restored.state == "target_preview"
        assert restored.candidate["id"] == "obj_001"


class TestWakeWordEvent:
    def test_roundtrip(self):
        evt = WakeWordEvent(
            wake_word="두비야",
            audio_path="/tmp/doobe_wake_xyz.wav",
            duration_sec=5.0,
        )
        encoded = evt.to_dict()
        assert encoded["wake_word"] == "두비야"
        assert encoded["audio_path"] == "/tmp/doobe_wake_xyz.wav"
        assert encoded["audio_format"]["sample_rate"] == 16000

        restored = WakeWordEvent.from_dict(encoded)
        assert restored.audio_format.sample_rate == 16000
        assert restored.duration_sec == 5.0

    def test_failed_recording_audio_path_none(self):
        evt = WakeWordEvent(wake_word="두비", audio_path=None)
        assert evt.to_dict()["audio_path"] is None
