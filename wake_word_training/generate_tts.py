"""
gTTS + pydub을 이용한 "두비야" 합성 음성 데이터 생성
실제 녹음 샘플을 보강하는 용도로 사용합니다.

Requirements:
    pip install gtts pydub

Usage:
    python generate_tts.py
"""

import io
from pathlib import Path

try:
    from gtts import gTTS
    from pydub import AudioSegment
except ImportError:
    raise ImportError("pip install gtts pydub 를 먼저 실행하세요.")

SAMPLE_RATE = 16000
TARGET_DURATION_MS = 1500

# "두비"를 핵심으로 학습 — "두비야" 발화 시 "두비" 구간에서 탐지됨
PHRASES = ["두비", "두비!", "두비~", "두비야", "두비야!"]

# 속도 변형 배수 (느림 ~ 빠름)
SPEED_FACTORS = [0.80, 0.85, 0.90, 0.95, 1.00, 1.05, 1.10, 1.15, 1.20]

# 앞 묵음 패딩 변형 (ms)
SILENCE_PREFIXES_MS = [0, 100, 200]


def tts_to_segment(text: str) -> AudioSegment:
    tts = gTTS(text=text, lang="ko", slow=False)
    buf = io.BytesIO()
    tts.write_to_fp(buf)
    buf.seek(0)
    return AudioSegment.from_file(buf, format="mp3")


def change_speed(segment: AudioSegment, factor: float) -> AudioSegment:
    """프레임 레이트 조작으로 재생 속도 변경 후 원본 레이트로 복원."""
    new_rate = int(segment.frame_rate * factor)
    modified = segment._spawn(segment.raw_data, overrides={"frame_rate": new_rate})
    return modified.set_frame_rate(segment.frame_rate)


def to_wav16k(segment: AudioSegment) -> AudioSegment:
    return segment.set_frame_rate(SAMPLE_RATE).set_channels(1).set_sample_width(2)


def pad_or_trim(segment: AudioSegment, target_ms: int = TARGET_DURATION_MS) -> AudioSegment:
    if len(segment) < target_ms:
        return segment + AudioSegment.silent(duration=target_ms - len(segment))
    return segment[:target_ms]


def main() -> None:
    output_dir = Path("data/positive")
    output_dir.mkdir(parents=True, exist_ok=True)

    existing = len(list(output_dir.glob("tts_*.wav")))
    count = 0

    print("TTS 샘플 생성 시작...")

    for phrase in PHRASES:
        print(f"  구문: '{phrase}'")
        try:
            base = tts_to_segment(phrase)
        except Exception as e:
            print(f"  TTS 실패 ({phrase}): {e}")
            continue

        for speed in SPEED_FACTORS:
            sped = change_speed(base, speed)

            for silence_ms in SILENCE_PREFIXES_MS:
                if silence_ms > 0:
                    sample = AudioSegment.silent(duration=silence_ms) + sped
                else:
                    sample = sped

                sample = pad_or_trim(sample)
                sample = to_wav16k(sample)

                filepath = output_dir / f"tts_{existing + count:04d}.wav"
                sample.export(str(filepath), format="wav")
                count += 1

    print(f"\n완료: TTS 샘플 {count}개 생성 → {output_dir}/")
    print(f"  총 positive 샘플: {existing + count}개")


if __name__ == "__main__":
    main()
