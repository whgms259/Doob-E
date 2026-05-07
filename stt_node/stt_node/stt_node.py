#!/usr/bin/env python3
"""STTNode — consumes /voice/wake_word and publishes /system/command.

Behaviour (preserved verbatim from the previous monolithic ``server.py``):
  1. Subscribe to ``/voice/wake_word`` (audio_path attached, INTERFACES.md §5)
  2. Pass the wav file straight to OpenAI gpt-4o-transcribe (file upload —
     no in-memory re-encoding) for Korean transcription
  3. Pass the transcript to ``command_parser.parse_command`` (GPT-4o, sungyu
     module under Doob-E-sungyu/stt/stt/) which produces the /system/command JSON
  4. Validate the command dict against the Command dataclass and publish on
     ``/system/command``
  5. Delete the wav file (audio file ownership transfers from wake_word_node
     to here per INTERFACES.md §5)

Microphone ownership: this node never touches the microphone. wav files are
produced by ``wake_word_node`` and consumed via ``audio_path``.

Configuration (env vars, all optional):
  DOOBE_SUNGYU_STT_DIR   — override path to Doob-E-sungyu/stt/stt/ (sys.path inj.)
  ROBOT_STT_ENV_FILE     — .env file with OPENAI_API_KEY (default: <stt dir>/.env)
  OPENAI_MODEL_STT       — STT model id (default "gpt-4o-transcribe")
  OPENAI_STT_LANGUAGE    — transcription language (default "ko")
"""
from __future__ import annotations

import os
import sys
from typing import Optional

import rclpy

from common.doobe_node import DoobENode

from .pipeline import (
    delete_audio,
    extract_audio_path,
    is_audio_file_readable,
    validate_command_payload,
)


# ---------------------------------------------------------------------------
# command_parser import — sys.path injection (server.py-equivalent pattern).
# TODO: once Doob-E-sungyu/stt/ is restructured as a colcon-installable
# package, remove this hack.
# ---------------------------------------------------------------------------

_DEFAULT_SUNGYU_STT_DIR = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "..", "Doob-E-sungyu", "stt", "stt")
)
SUNGYU_STT_DIR = os.environ.get("DOOBE_SUNGYU_STT_DIR", _DEFAULT_SUNGYU_STT_DIR)
if SUNGYU_STT_DIR not in sys.path:
    sys.path.insert(0, SUNGYU_STT_DIR)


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
        self._load_command_parser()

        self.get_logger().info(
            f"stt_node ready — model={self.stt_model} language={self.stt_language} "
            f"parser_dir={SUNGYU_STT_DIR}"
        )

    # ---- one-time setup --------------------------------------------------

    def _load_env(self) -> None:
        env_path = os.environ.get(
            "ROBOT_STT_ENV_FILE",
            os.path.join(SUNGYU_STT_DIR, ".env"),
        )
        try:
            from dotenv import load_dotenv
            load_dotenv(env_path)
        except Exception as exc:                    # noqa: BLE001
            self.get_logger().warning(f"dotenv load skipped: {exc}")

    def _load_openai_client(self) -> None:
        from openai import OpenAI
        self.openai_client = OpenAI()

    def _load_command_parser(self) -> None:
        from command_parser import parse_command   # type: ignore[import]
        self._parse_command = parse_command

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

    def _transcribe(self, wav_path: str) -> str:
        """Upload wav to OpenAI for STT and return the transcript."""
        with open(wav_path, "rb") as f:
            response = self.openai_client.audio.transcriptions.create(
                model=self.stt_model,
                file=f,
                language=self.stt_language,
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
