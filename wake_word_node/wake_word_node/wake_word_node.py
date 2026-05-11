#!/usr/bin/env python3
"""WakeWordNode — owns the microphone for the entire DooB-E system.

Behaviour (preserved verbatim from the previous monolithic ``server.py``):
  1. Open the mic via ``WakeupWord`` (openWakeWord + sklearn classifier)
  2. Block until "두비"/"두비야" is detected
  3. Close the detection stream, immediately re-open the mic for fixed-length
     5-second recording (``sounddevice.rec``)
  4. Save 16 kHz mono PCM s16le wav to ``/tmp/doobe_wake_<token>.wav``
  5. Publish ``WakeWordEvent`` JSON on ``/voice/wake_word`` (see
     ``common.interfaces.WakeWordEvent`` and INTERFACES.md §5)
  6. Loop. On startup, best-effort cleanup of stale ``doobe_wake_*.wav``
     files older than ``CLEANUP_AGE_SEC``.

Microphone ownership: this node holds the mic exclusively. ``stt_node``
consumes the wav file produced here, never the mic itself.

Configuration (env vars, all optional):
  ROBOT_WAKE_WORD_MODEL      — classifier .pkl path (default doobE.pkl bundled in this package)
  ROBOT_WAKE_WORD_THRESHOLD  — detection threshold (default 0.5)
  ROBOT_WAKE_WORD_DEVICE     — sounddevice input device index. 미설정 시 시스템 default 디바이스 사용 (포터블)
  ROBOT_WAKE_WORD_LABEL      — label string published on /voice/wake_word (default "두비야")
  ROBOT_STT_RECORD_SECONDS   — record length after wake (default 5)
  ROBOT_STT_SAMPLE_RATE      — record sample rate (default 16000)
"""
from __future__ import annotations

import os
from typing import Any, Dict, Optional

import rclpy

from common.doobe_node import DoobENode
from common.interfaces import AudioFormat, WakeWordEvent

from .audio_files import (
    AUDIO_DIR,
    cleanup_stale_audio,
    make_audio_path,
    write_wav,
)


_PACKAGE_DIR = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------

class WakeWordNode(DoobENode):
    def __init__(self) -> None:
        super().__init__("wake_word_node")

        self.model_path = os.environ.get(
            "ROBOT_WAKE_WORD_MODEL",
            os.path.join(_PACKAGE_DIR, "models", "doobE.pkl"),
        )
        self.threshold = float(os.environ.get("ROBOT_WAKE_WORD_THRESHOLD", "0.5"))
        # device=None → sounddevice 시스템 default 입력 디바이스 사용. 머신마다 다른 인덱스
        # 하드코딩하지 않기 위함. 명시 필요 시 ROBOT_WAKE_WORD_DEVICE env로 override.
        _device_env = os.environ.get("ROBOT_WAKE_WORD_DEVICE")
        self.device = int(_device_env) if _device_env not in (None, "") else None
        self.wake_word_label = os.environ.get("ROBOT_WAKE_WORD_LABEL", "두비야")
        self.record_seconds = float(os.environ.get("ROBOT_STT_RECORD_SECONDS", "5"))
        self.sample_rate = int(os.environ.get("ROBOT_STT_SAMPLE_RATE", "16000"))

        self.publisher = self.create_json_publisher("/voice/wake_word")
        # 마이크 락: web_bridge가 결정 (manual 토글 또는 robot.state 자동 락) → 여기 구독.
        # 락 상태에서 wake word 감지돼도 publish skip — 로봇 동작 중 모터 소음 오감지 차단.
        self.mic_locked: bool = False
        self.create_json_subscription("/system/mic_locked", self._on_mic_locked)

        # Defer heavy imports until init runs (so unit tests can import this
        # module without sounddevice/openwakeword installed).
        from .wakeup_word import WakeupWord
        self.detector = WakeupWord(
            model_path=self.model_path,
            threshold=self.threshold,
            device=self.device,
        )

        removed = cleanup_stale_audio()
        if removed:
            self.get_logger().info(f"cleaned up {removed} stale wav files in {AUDIO_DIR}")

        self.get_logger().info(
            f"wake_word_node ready — model={self.model_path} "
            f"threshold={self.threshold} device={self.device} "
            f"record={self.record_seconds:.1f}s @ {self.sample_rate}Hz"
        )

    # ---- main loop -------------------------------------------------------

    def run_forever(self) -> None:
        """Blocking detect → record → publish loop. Returns on rclpy shutdown."""
        while rclpy.ok():
            try:
                self.detector.wait_for_wakeword()   # blocks until "두비" detected
            except Exception as exc:                # noqa: BLE001 — keep node alive
                self.get_logger().error(f"wake detection failed: {exc}")
                continue

            if self.mic_locked:
                self.get_logger().info("wake word detected but mic is locked — skipping")
                rclpy.spin_once(self, timeout_sec=0.0)
                continue

            # Stage 1 — 감지 직후 즉시 listening publish. UI가 voice pill을 5초 녹음
            # 끝나기 전에 즉각 갱신하기 위함. stt_node는 audio_path=None이라 skip (정상).
            self._publish_event(audio_path=None, stage="listening")
            rclpy.spin_once(self, timeout_sec=0.0)

            # Stage 2 — 5초 녹음 후 audio_path 포함해서 publish. stt_node가 처리.
            audio_path = self._record_command_audio()
            self._publish_event(audio_path, stage="recorded")
            rclpy.spin_once(self, timeout_sec=0.0)

    def _on_mic_locked(self, payload: Dict[str, Any]) -> None:
        new_locked = bool(payload.get("locked"))
        if new_locked != self.mic_locked:
            self.mic_locked = new_locked
            self.get_logger().info(f"mic {'LOCKED' if new_locked else 'UNLOCKED'}")

    # ---- recording -------------------------------------------------------

    def _record_command_audio(self) -> Optional[str]:
        """Record ``record_seconds`` of mono PCM and write to /tmp. Returns path or None on failure."""
        try:
            import numpy as np
            import sounddevice as sd
        except ImportError as exc:
            self.get_logger().error(f"sounddevice/numpy unavailable: {exc}")
            return None

        sample_count = int(self.sample_rate * self.record_seconds)
        self.get_logger().info(
            f"recording command audio: {self.record_seconds:.1f}s on device={self.device}"
        )
        try:
            audio = sd.rec(
                sample_count,
                samplerate=self.sample_rate,
                channels=1,
                dtype="int16",
                device=self.device,
            )
            sd.wait()
        except Exception as exc:                    # noqa: BLE001
            self.get_logger().error(f"recording failed: {exc}")
            return None

        flat = np.asarray(audio, dtype=np.int16).reshape(-1)
        if flat.size == 0:
            self.get_logger().warning("empty audio buffer — skipping")
            return None

        path = make_audio_path()
        try:
            write_wav(path, flat, self.sample_rate)
        except Exception as exc:                    # noqa: BLE001
            self.get_logger().error(f"wav write failed: {exc}")
            return None
        return str(path)

    # ---- publish ---------------------------------------------------------

    def _publish_event(self, audio_path: Optional[str], stage: str = "recorded") -> None:
        event = WakeWordEvent(
            wake_word=self.wake_word_label,
            audio_path=audio_path,
            stage=stage,
            duration_sec=self.record_seconds,
            audio_format=AudioFormat(sample_rate=self.sample_rate),
        )
        self.publish_json(self.publisher, event.to_dict())
        self.get_logger().info(
            f"published /voice/wake_word: stage={stage} {self.wake_word_label} "
            f"audio_path={audio_path}"
        )


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None) -> None:
    rclpy.init(args=args)
    node = WakeWordNode()
    try:
        node.run_forever()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.detector.stop_stream()
        except Exception:                            # noqa: BLE001
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
