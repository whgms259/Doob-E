"""
negative 샘플 자동 생성 스크립트
"두비"가 포함되지 않은 오디오를 생성합니다.

생성 방식:
  1. 가우시안 화이트 노이즈 / 핑크 노이즈
  2. gTTS로 "두비" 외 한국어 단어들 합성
  3. 침묵 구간

Requirements: pip install gtts pydub
Usage: python generate_negatives.py
"""

import io
import wave
import numpy as np
from pathlib import Path

try:
    from gtts import gTTS
    from pydub import AudioSegment
    HAS_GTTS = True
except ImportError:
    HAS_GTTS = False
    print("gTTS 없음 — 노이즈 샘플만 생성합니다. (pip install gtts pydub)")

SAMPLE_RATE = 16000
DURATION_SEC = 1.5
N_SAMPLES = int(SAMPLE_RATE * DURATION_SEC)

# "두비" 음절이 없는 한국어 단어들
NEGATIVE_PHRASES = [
    "안녕", "로봇", "시작", "정지", "완료",
    "작업", "공구", "볼트", "너트", "정리",
    "감사", "네", "아니요", "잠깐", "멈춰",
    "오케이", "알겠어", "좋아", "고마워", "여기",
    "저기", "이거", "그거", "뭐야", "왜",
]


def save_wav_int16(audio: np.ndarray, filepath: str) -> None:
    audio_clipped = np.clip(audio, -32768, 32767).astype(np.int16)
    with wave.open(filepath, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(audio_clipped.tobytes())


def make_white_noise(n: int = N_SAMPLES, amplitude: int = 3000) -> np.ndarray:
    return (np.random.randn(n) * amplitude).astype(np.float32)


def make_pink_noise(n: int = N_SAMPLES, amplitude: int = 3000) -> np.ndarray:
    # Voss-McCartney pink noise approximation
    cols = 16
    rows = n
    array = np.zeros((rows, cols))
    for i in range(cols):
        step = 2 ** i
        array[::step, i] = np.random.randn(int(np.ceil(rows / step)))
        # forward-fill
        for j in range(1, rows):
            if array[j, i] == 0:
                array[j, i] = array[j - 1, i]
    pink = array.sum(axis=1)
    pink = pink / pink.std() * amplitude
    return pink.astype(np.float32)


def make_silence(n: int = N_SAMPLES, noise_floor: int = 100) -> np.ndarray:
    return (np.random.randn(n) * noise_floor).astype(np.float32)


def tts_to_wav_array(text: str) -> np.ndarray | None:
    try:
        tts = gTTS(text=text, lang="ko", slow=False)
        buf = io.BytesIO()
        tts.write_to_fp(buf)
        buf.seek(0)
        seg = AudioSegment.from_file(buf, format="mp3")
        seg = seg.set_frame_rate(SAMPLE_RATE).set_channels(1).set_sample_width(2)
        # pad or trim to N_SAMPLES
        raw = np.frombuffer(seg.raw_data, dtype=np.int16).astype(np.float32)
        if len(raw) < N_SAMPLES:
            raw = np.pad(raw, (0, N_SAMPLES - len(raw)))
        else:
            raw = raw[:N_SAMPLES]
        return raw
    except Exception as e:
        print(f"  TTS 실패 ({text}): {e}")
        return None


def main() -> None:
    output_dir = Path("data/negative")
    output_dir.mkdir(parents=True, exist_ok=True)
    existing = len(list(output_dir.glob("*.wav")))
    count = 0

    print("negative 샘플 자동 생성 시작...\n")

    # 1. 화이트 노이즈 (진폭 다양하게)
    print("[1/3] 화이트/핑크 노이즈 생성...")
    for amp in [500, 1000, 2000, 3000, 5000]:
        save_wav_int16(make_white_noise(amplitude=amp),
                       str(output_dir / f"neg_{existing + count:04d}.wav"))
        count += 1
        save_wav_int16(make_pink_noise(amplitude=amp),
                       str(output_dir / f"neg_{existing + count:04d}.wav"))
        count += 1

    # 2. 침묵 구간
    print("[2/3] 침묵 샘플 생성...")
    for _ in range(10):
        save_wav_int16(make_silence(),
                       str(output_dir / f"neg_{existing + count:04d}.wav"))
        count += 1

    # 3. 한국어 TTS (두비 외 단어)
    if HAS_GTTS:
        print("[3/3] 한국어 TTS 샘플 생성...")
        for phrase in NEGATIVE_PHRASES:
            audio = tts_to_wav_array(phrase)
            if audio is not None:
                save_wav_int16(audio,
                               str(output_dir / f"neg_{existing + count:04d}.wav"))
                count += 1
                print(f"  '{phrase}' 저장")
    else:
        print("[3/3] gTTS 없음 — 스킵")

    print(f"\n완료: negative 샘플 {count}개 생성 → {output_dir}/")


if __name__ == "__main__":
    main()
