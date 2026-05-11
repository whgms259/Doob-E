#!/usr/bin/env python3
"""STTNode — consumes /voice/wake_word and publishes /system/command.

Behaviour (preserved verbatim from the previous monolithic ``server.py``):
  1. Subscribe to ``/voice/wake_word`` (audio_path attached, INTERFACES.md §5)
  2. Pass the wav file straight to OpenAI gpt-4o-transcribe (file upload —
     no in-memory re-encoding) for Korean transcription
  3. Pass the transcript to ``command_parser.parse_command`` (GPT-4o, now
     bundled inside this package) which produces the /system/command JSON
  4. Validate the command dict against the Command dataclass and publish on
     ``/system/command``
  5. Delete the wav file (audio file ownership transfers from wake_word_node
     to here per INTERFACES.md §5)

Microphone ownership: this node never touches the microphone. wav files are
produced by ``wake_word_node`` and consumed via ``audio_path``.

Configuration (env vars, all optional):
  ROBOT_STT_ENV_FILE     — .env file with OPENAI_API_KEY (default: bundled .env next to this module)
  OPENAI_MODEL_STT       — STT model id (default "gpt-4o-transcribe")
  OPENAI_STT_LANGUAGE    — transcription language (default "ko")
"""
from __future__ import annotations

import os
from typing import Optional

import rclpy

from common.doobe_node import DoobENode

from .command_parser import parse_command
from .pipeline import (
    delete_audio,
    extract_audio_path,
    is_audio_file_readable,
    validate_command_payload,
)


_PACKAGE_DIR = os.path.dirname(os.path.abspath(__file__))


class STTNode(DoobENode):
    def __init__(self) -> None:
        super().__init__("stt_node")

        self.stt_model = os.environ.get("OPENAI_MODEL_STT", "gpt-4o-transcribe")
        self.stt_language = os.environ.get("OPENAI_STT_LANGUAGE", "ko")

        self.command_pub = self.create_json_publisher("/system/command")
        self.create_json_subscription("/voice/wake_word", self._on_wake_event)

        # Heavy imports deferred to instantiation so unit tests of pipeline.py
        # don't require openai/dotenv installed.
        self._load_env()
        self._load_openai_client()
        self._parse_command = parse_command

        self.get_logger().info(
            f"stt_node ready — model={self.stt_model} language={self.stt_language}"
        )

    # ---- one-time setup --------------------------------------------------

    def _load_env(self) -> None:
        env_path = os.environ.get(
            "ROBOT_STT_ENV_FILE",
            os.path.join(_PACKAGE_DIR, ".env"),
        )
        try:
            from dotenv import load_dotenv
            load_dotenv(env_path)
        except Exception as exc:                    # noqa: BLE001
            self.get_logger().warning(f"dotenv load skipped: {exc}")

    def _load_openai_client(self) -> None:
        from openai import OpenAI
        self.openai_client = OpenAI()

    # ---- subscription callback ------------------------------------------

    def _on_wake_event(self, payload: dict) -> None:
        audio_path = extract_audio_path(payload)
        if audio_path is None:
            self.get_logger().warning(
                "wake event missing or invalid audio_path — skipping"
            )
            return
        if not is_audio_file_readable(audio_path):
            self.get_logger().error(f"audio file unreadable: {audio_path}")
            delete_audio(audio_path)                # try to clean up anyway
            return

        try:
            transcript = self._transcribe(audio_path)
        except Exception as exc:                    # noqa: BLE001
            self.get_logger().error(f"transcription failed: {exc}")
            delete_audio(audio_path)
            return
        finally:
            # Audio is consumed regardless of downstream success/failure
            # (INTERFACES.md §5: ownership transfers to stt_node).
            pass

        delete_audio(audio_path)

        text = (transcript or "").strip()
        if not text:
            self.get_logger().warning("empty transcript — skipping parse")
            return

        self.get_logger().info(f"transcript: {text}")

        try:
            command_payload = self._parse_command(text)
        except Exception as exc:                    # noqa: BLE001
            self.get_logger().error(f"command parsing failed: {exc}")
            return

        command = validate_command_payload(command_payload)
        if command is None:
            self.get_logger().error(
                f"parser produced malformed command — dropped. payload keys: "
                f"{list(command_payload.keys()) if isinstance(command_payload, dict) else type(command_payload)}"
            )
            return

        self.publish_json(self.command_pub, command.to_dict())
        self.get_logger().info(
            f"published /system/command: action={command.action} "
            f"targets={command.targets} exclude={command.exclude} "
            f"keep_count={len(command.keep)}"
        )

    # ---- transcription ---------------------------------------------------

    STT_DOMAIN_PROMPT = (
        "두비야, 정리해줘, 잡아줘, 들어줘, 정지, 멈춰, 스톱. "
        "색상: 빨간색, 파란색, 초록색. "
        "물건: 너트, 볼트, 공구. "
        "모양: 정사각형, 육각형, 십자. "
        "공구: 망치, 드라이버, 펜치, 박스렌치, 몽키스패너. "
        "수량: 1개, 2개, 3개 남기고. 빼고 정리해줘."
    )

    def _transcribe(self, wav_path: str) -> str:
        """Upload wav to OpenAI for STT and return the transcript.

        prompt 파라미터로 도메인 어휘 bias — STT가 너트/볼트/공구/색상 등을
        오인식하는 회귀 방어 (예: '너트' → '노트', '볼트' → '보트').
        """
        with open(wav_path, "rb") as f:
            response = self.openai_client.audio.transcriptions.create(
                model=self.stt_model,
                file=f,
                language=self.stt_language,
                prompt=self.STT_DOMAIN_PROMPT,
            )
        return response.text


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None) -> None:
    rclpy.init(args=args)
    node = STTNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
