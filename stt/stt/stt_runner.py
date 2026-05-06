import json
import queue
import tempfile
import threading
from pathlib import Path

import numpy as np
import sounddevice as sd
import soundfile as sf
from dotenv import load_dotenv
from openai import OpenAI

from command_parser import parse_command

load_dotenv(Path(__file__).parent / ".env")

SAMPLE_RATE = 16000
CHANNELS = 1


def record_until_enter() -> "tuple[np.ndarray, int]":
    input("▶ Enter를 누르면 녹음 시작...")
    print("● 녹음 중... 한 번 더 Enter를 누르면 종료합니다.")

    audio_queue: "queue.Queue" = queue.Queue()
    stop_event = threading.Event()

    def callback(indata, frames, time_info, status):
        if status:
            print(f"[sounddevice status] {status}")
        audio_queue.put(indata.copy())

    def wait_for_enter():
        input()
        stop_event.set()

    threading.Thread(target=wait_for_enter, daemon=True).start()

    chunks = []
    with sd.InputStream(samplerate=SAMPLE_RATE, channels=CHANNELS, dtype="int16", callback=callback):
        while not stop_event.is_set():
            try:
                chunks.append(audio_queue.get(timeout=0.1))
            except queue.Empty:
                continue

    while not audio_queue.empty():
        chunks.append(audio_queue.get_nowait())

    print("■ 녹음 종료.")
    audio = np.concatenate(chunks, axis=0) if chunks else np.zeros((0, CHANNELS), dtype="int16")
    return audio, SAMPLE_RATE


def transcribe(audio, sample_rate: int) -> str:
    client = OpenAI()
    with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as tmp:
        tmp_path = tmp.name
    try:
        sf.write(tmp_path, audio, sample_rate)
        with open(tmp_path, "rb") as f:
            response = client.audio.transcriptions.create(
                model="gpt-4o-transcribe",
                file=f,
                language="ko",
            )
        return response.text
    finally:
        Path(tmp_path).unlink(missing_ok=True)


if __name__ == "__main__":
    audio, sr = record_until_enter()
    if len(audio) == 0:
        print("녹음된 오디오가 없습니다.")
        raise SystemExit(1)

    print("\n[1/2] 음성 인식 중...")
    text = transcribe(audio, sr)
    print(f"  STT 결과: {text}")

    print("\n[2/2] 명령 파싱 중...")
    payload = parse_command(text)
    print("\n=== 최종 페이로드 ===")
    print(json.dumps(payload, indent=2, ensure_ascii=False))
