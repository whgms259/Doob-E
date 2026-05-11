#!/usr/bin/env python3
"""STT prompt biasing 효과 비교 스크립트.

OpenAI gpt-4o-transcribe를 prompt 유무 두 가지로 같은 wav에 돌려
도메인 어휘 bias 효과 확인.

사용법:
    # 단일 wav
    python3 compare_stt_prompt.py /path/to/audio.wav

    # 여러 wav 일괄
    python3 compare_stt_prompt.py recording1.wav recording2.wav recording3.wav

    # 디렉토리 전체 (*.wav)
    python3 compare_stt_prompt.py /path/to/wav_dir/

환경:
    OPENAI_API_KEY env 또는 ~/doobE/src/stt_node/stt_node/.env 필요.

출력:
    파일별로 [no_prompt] / [biased]  두 transcript를 나란히 표시.
    같으면 '동일', 다르면 diff 강조.
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

# .env 자동 로드 (stt_node와 동일 경로)
try:
    from dotenv import load_dotenv
    _env_path = Path(__file__).parent.parent / "stt_node" / ".env"
    if _env_path.exists():
        load_dotenv(_env_path)
except ImportError:
    pass

from openai import OpenAI


# server.py / stt_node.py와 동일한 prompt — 변경 시 양쪽 sync 유지
STT_DOMAIN_PROMPT = (
    "두비야, 정리해줘, 잡아줘, 들어줘, 정지, 멈춰, 스톱. "
    "색상: 빨간색, 파란색, 초록색. "
    "물건: 너트, 볼트, 공구. "
    "모양: 정사각형, 육각형, 십자. "
    "공구: 망치, 드라이버, 플라이어, 렌치, 몽키. "
    "수량: 1개, 2개, 3개 남기고. 빼고 정리해줘."
)

MODEL = os.environ.get("OPENAI_MODEL_STT", "gpt-4o-transcribe")
LANGUAGE = os.environ.get("OPENAI_STT_LANGUAGE", "ko")


def transcribe(client: OpenAI, wav_path: Path, prompt: str | None) -> str:
    with open(wav_path, "rb") as f:
        kwargs = {"model": MODEL, "file": f, "language": LANGUAGE}
        if prompt:
            kwargs["prompt"] = prompt
        response = client.audio.transcriptions.create(**kwargs)
    return response.text.strip()


def collect_wav_paths(args: list[str]) -> list[Path]:
    paths: list[Path] = []
    for arg in args:
        p = Path(arg).expanduser()
        if p.is_dir():
            paths.extend(sorted(p.glob("*.wav")))
        elif p.suffix.lower() == ".wav" and p.exists():
            paths.append(p)
        else:
            print(f"[WARN] skipping (not a wav file/dir): {arg}", file=sys.stderr)
    return paths


def main(argv: list[str]) -> int:
    if not argv:
        print(__doc__, file=sys.stderr)
        return 1

    wav_paths = collect_wav_paths(argv)
    if not wav_paths:
        print("[ERROR] no valid wav files", file=sys.stderr)
        return 1

    if not os.environ.get("OPENAI_API_KEY"):
        print("[ERROR] OPENAI_API_KEY not set. Check .env or env var.", file=sys.stderr)
        return 1

    client = OpenAI()
    print(f"STT model: {MODEL}  language: {LANGUAGE}")
    print(f"Prompt: {STT_DOMAIN_PROMPT[:80]}...")
    print(f"Testing {len(wav_paths)} file(s)")
    print("=" * 80)

    diff_count = 0
    for i, wav in enumerate(wav_paths, 1):
        print(f"\n[{i}/{len(wav_paths)}] {wav.name}")
        try:
            no_prompt = transcribe(client, wav, prompt=None)
            biased = transcribe(client, wav, prompt=STT_DOMAIN_PROMPT)
        except Exception as exc:
            print(f"  [ERROR] {exc}")
            continue
        same = no_prompt == biased
        marker = "동일" if same else "다름"
        print(f"  no_prompt: {no_prompt!r}")
        print(f"  biased   : {biased!r}")
        print(f"  → {marker}")
        if not same:
            diff_count += 1

    print("\n" + "=" * 80)
    print(f"요약: 총 {len(wav_paths)}건 중 {diff_count}건이 prompt로 transcript 변경됨")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
