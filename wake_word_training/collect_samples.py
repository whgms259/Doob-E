"""
두비야 웨이크워드 학습 데이터 수집기

Usage:
    python collect_samples.py --mode positive --count 50   # "두비야" 녹음
    python collect_samples.py --mode negative --count 50   # 배경음/다른 말 녹음
"""

import argparse
import wave
import numpy as np
import sounddevice as sd
from pathlib import Path

SAMPLE_RATE = 16000
DURATION_SEC = 1.5
CHANNELS = 1
MIN_RMS = 50  # 너무 조용한 녹음 거르기
DEFAULT_DEVICE = 6  # C270 HD WEBCAM: USB Audio (hw:1,0)


def record_once(duration: float = DURATION_SEC, device: int = DEFAULT_DEVICE) -> np.ndarray:
    n_samples = int(duration * SAMPLE_RATE)
    audio = sd.rec(n_samples, samplerate=SAMPLE_RATE, channels=CHANNELS, dtype="int16", device=device)
    sd.wait()
    return audio.flatten()


def save_wav(audio: np.ndarray, filepath: str) -> None:
    with wave.open(filepath, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)  # int16
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(audio.tobytes())


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["positive", "negative"], default="positive")
    parser.add_argument("--count", type=int, default=50, help="수집할 샘플 수")
    parser.add_argument("--duration", type=float, default=DURATION_SEC, help="녹음 시간(초)")
    parser.add_argument("--device", type=int, default=DEFAULT_DEVICE, help="마이크 device index")
    args = parser.parse_args()

    save_dir = Path(f"data/{args.mode}")
    save_dir.mkdir(parents=True, exist_ok=True)
    existing = len(list(save_dir.glob("*.wav")))

    if args.mode == "positive":
        print(f"\n[POSITIVE] '두비' 샘플 수집 (목표: {args.count}개, 기존: {existing}개)")
        print("  '두비' 또는 '두비야' 둘 다 말해도 됩니다. '두비' 구간이 핵심입니다.")
        prompt = "준비 완료 시 Enter → '두비' (또는 '두비야')라고 말하세요"
    else:
        print(f"\n[NEGATIVE] 배경음/노이즈 샘플 수집 (목표: {args.count}개, 기존: {existing}개)")
        print("  '두비야' 외 아무 말이나, 또는 주변 소음을 녹음하세요.")
        prompt = "준비 완료 시 Enter → 배경음을 녹음하세요"

    collected = 0
    idx = existing

    while collected < args.count:
        print(f"\n[{collected + 1}/{args.count}] {prompt}: ", end="", flush=True)
        input()

        print(f"  녹음 중... ({args.duration}초)", end="\r", flush=True)
        audio = record_once(args.duration, device=args.device)

        rms = float(np.sqrt(np.mean(audio.astype(np.float32) ** 2)))
        if rms < MIN_RMS:
            print(f"  너무 조용합니다 (RMS={rms:.1f}). 다시 시도합니다.")
            continue

        filepath = save_dir / f"sample_{idx:04d}.wav"
        save_wav(audio, str(filepath))
        print(f"  저장: {filepath.name}  (RMS={rms:.1f})")
        collected += 1
        idx += 1

    print(f"\n완료: {collected}개 저장 → {save_dir}/")


if __name__ == "__main__":
    main()
