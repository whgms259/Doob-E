"""Unit tests for common.status_emitter."""
import pytest

from common.interfaces import RobotStatusError, TaskProgress
from common.status_emitter import StatusEmitter


class TestStatusEmitterCallableChannel:
    def test_emit_to_callable_channel(self):
        captured = []
        emitter = StatusEmitter(channel=captured.append)

        emitter.emit(state="moving", message="approach")

        assert len(captured) == 1
        assert captured[0]["state"] == "moving"
        assert captured[0]["message"] == "approach"
        assert captured[0]["topic"] == "/robot/status"

    def test_invalid_state_rejected(self):
        captured = []
        emitter = StatusEmitter(channel=captured.append)

        with pytest.raises(ValueError):
            emitter.emit(state="approach_pose_ready")

        # nothing was sent
        assert captured == []

    def test_task_progress_dict_accepted(self):
        captured = []
        emitter = StatusEmitter(channel=captured.append)

        emitter.emit(
            state="moving",
            task_progress={"current": 1, "total": 3},
        )

        assert captured[0]["task_progress"] == {"current": 1, "total": 3}

    def test_task_progress_dataclass_accepted(self):
        captured = []
        emitter = StatusEmitter(channel=captured.append)

        emitter.emit(
            state="moving",
            task_progress=TaskProgress(current=2, total=5),
        )

        assert captured[0]["task_progress"] == {"current": 2, "total": 5}

    def test_error_dict_accepted(self):
        captured = []
        emitter = StatusEmitter(channel=captured.append)

        emitter.emit(state="error", error={"type": "target_pose", "recoverable": False})

        assert captured[0]["error"]["type"] == "target_pose"

    def test_phase_optional(self):
        captured = []
        emitter = StatusEmitter(channel=captured.append)

        emitter.emit(state="moving", phase="approach_reached")
        assert captured[0]["phase"] == "approach_reached"

    def test_unsupported_channel_raises(self):
        emitter = StatusEmitter(channel="unknown")
        with pytest.raises(ValueError):
            emitter.emit(state="idle")


class TestStatusEmitterStdoutChannel:
    def test_stdout_prints_one_json_line(self, capsys):
        emitter = StatusEmitter(channel="stdout")
        emitter.emit(state="picking", message="grabbing")

        out = capsys.readouterr().out.strip()
        # one JSON line
        import json
        parsed = json.loads(out)
        assert parsed["state"] == "picking"
        assert parsed["message"] == "grabbing"
