"""TTS (text-to-speech) — OpenAI gpt-4o-mini-tts wrapper.

Verbatim from ``robot_web/server.py:1322-1372``. Returns MP3 bytes; the
HTTP handler streams them to the browser.
"""
from __future__ import annotations

import os
from pathlib import Path
from tempfile import NamedTemporaryFile


# Defaults match server.py
TTS_MODEL = os.environ.get("ROBOT_TTS_MODEL", "gpt-4o-mini-tts")
TTS_VOICE = os.environ.get("ROBOT_TTS_VOICE", "onyx")
TTS_INSTRUCTIONS = os.environ.get(
    "ROBOT_TTS_INSTRUCTIONS",
    "친근하고 또박또박한 한국어 안내 톤으로 말해 주세요.",
)
TTS_MAX_CHARS = int(os.environ.get("ROBOT_TTS_MAX_CHARS", "160"))
TTS_ENABLED = os.environ.get("ROBOT_TTS_ENABLED", "1").lower() not in {"0", "false", "no", "off"}

# Reuse the STT .env path so OPENAI_API_KEY is loaded from one place.
# Bundled with stt_node now (was previously under Doob-E-sungyu/).
_DEFAULT_ENV_PATH = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "..", "stt_node", "stt_node", ".env")
)
TTS_ENV_FILE = os.environ.get("ROBOT_STT_ENV_FILE", _DEFAULT_ENV_PATH)


def synthesize_speech(text: str) -> bytes:
    """Render ``text`` to mp3 bytes via OpenAI TTS. Raises on failure.

    Behaviour preserved from server.py: empty text raises ValueError, text
    over ``TTS_MAX_CHARS`` is truncated with "...".
    """
    if not TTS_ENABLED:
        raise RuntimeError("TTS disabled by ROBOT_TTS_ENABLED")

    text = str(text or "").strip()
    if not text:
        raise ValueError("empty TTS text")
    if len(text) > TTS_MAX_CHARS:
        text = text[:TTS_MAX_CHARS].rstrip() + "..."

    try:
        from dotenv import load_dotenv
        load_dotenv(TTS_ENV_FILE)
    except Exception:                              # noqa: BLE001
        pass

    from openai import OpenAI                     # type: ignore[import]
    client = OpenAI()

    tmp = NamedTemporaryFile(suffix=".mp3", delete=False)
    tmp_path = tmp.name
    tmp.close()
    try:
        with client.audio.speech.with_streaming_response.create(
            model=TTS_MODEL,
            voice=TTS_VOICE,
            input=text,
            instructions=TTS_INSTRUCTIONS,
        ) as response:
            response.stream_to_file(tmp_path)
        return Path(tmp_path).read_bytes()
    finally:
        Path(tmp_path).unlink(missing_ok=True)
