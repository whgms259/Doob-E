"""
DooB-E 웨이크워드 탐지 모듈
Wake word: "두비야"

사용 예시 (단독 실행):
    python wakeup_word.py

ROS2 stt_node 에서 임포트:
    from wake_word.wakeup_word import WakeupWord
    ww = WakeupWord(model_path="...", threshold=0.7)
    ww.wait_for_wakeword()   # 블로킹 — "두비야" 감지 후 리턴
"""

import queue
import time
import numpy as np
import sounddevice as sd
import joblib
import openwakeword
from openwakeword.utils import AudioFeatures

SAMPLE_RATE = 16000
CHUNK_SIZE = 1280       # 80ms — openWakeWord 표준 청크 크기
N_FEATURE_FRAMES = 16   # train_wakeword.py 와 반드시 일치

DEFAULT_MODEL_PATH = "models/doobE.pkl"
DEFAULT_THRESHOLD = 0.5
DEFAULT_DEVICE = None  # None → sounddevice 시스템 default 입력 디바이스. 머신별 인덱스 하드코딩 회피.
WARMUP_CHUNKS = N_FEATURE_FRAMES  # 실제 오디오가 feature window를 채울 때까지 분류 보류
REQUIRED_CONSECUTIVE = 3          # 연속 N프레임 이상 threshold 초과 시에만 감지로 인정
COOLDOWN_CHUNKS = 20              # 감지 후 약 1.6초간 재판단 억제


class WakeupWord:
    """
    sounddevice 콜백으로 오디오를 수집하고,
    AudioFeatures 스트리밍 파이프라인으로 임베딩을 추출한 뒤,
    sklearn 분류기로 "두비야" 여부를 판단합니다.
    """

    def __init__(self, model_path: str = DEFAULT_MODEL_PATH, threshold: float = DEFAULT_THRESHOLD, device=DEFAULT_DEVICE):
        openwakeword.utils.download_models()
        self.classifier = joblib.load(model_path)
        self.audio_features = AudioFeatures()
        self.threshold = threshold
        self.device = device
        self.audio_queue: queue.Queue = queue.Queue(maxsize=60)
        self.stream = None
        self._running = False
        self._chunks_processed = 0   # 랜덤 초기 buffer 무시용 warmup 카운터
        self._consecutive = 0        # 연속 감지 프레임 수
        self._cooldown = 0           # 감지 후 재판단 억제 카운터

    # ------------------------------------------------------------------ #
    # 스트림 제어
    # ------------------------------------------------------------------ #

    def _audio_callback(self, indata, frames, time_info, status):
        """sounddevice 콜백 — 큐가 가득 차면 오래된 청크를 버립니다."""
        if self.audio_queue.full():
            try:
                self.audio_queue.get_nowait()
            except queue.Empty:
                pass
        self.audio_queue.put_nowait(indata[:, 0].copy())

    def start_stream(self) -> None:
        self.audio_features.reset()
        self._chunks_processed = 0
        self._consecutive = 0
        self._cooldown = 0
        self.stream = sd.InputStream(
            samplerate=SAMPLE_RATE,
            channels=1,
            dtype="int16",
            blocksize=CHUNK_SIZE,
            callback=self._audio_callback,
            device=self.device,
        )
        self._running = True
        self.stream.start()

    def stop_stream(self) -> None:
        self._running = False
        if self.stream:
            self.stream.stop()
            self.stream.close()
            self.stream = None

    # ------------------------------------------------------------------ #
    # 탐지 로직
    # ------------------------------------------------------------------ #

    def _get_confidence(self, chunk: np.ndarray) -> float:
        """오디오 청크 하나를 처리하고 wake word 확률 반환."""
        self.audio_features(chunk)
        self._chunks_processed += 1

        # reset() 직후 feature buffer는 랜덤 데이터로 채워져 있으므로
        # 실제 오디오가 window를 완전히 채울 때까지 분류하지 않는다
        if self._chunks_processed < WARMUP_CHUNKS:
            return 0.0

        features = self.audio_features.get_features(n_feature_frames=N_FEATURE_FRAMES)
        if features.shape[1] < N_FEATURE_FRAMES:
            return 0.0
        return float(self.classifier.predict_proba(features.reshape(1, -1))[0][1])

    def is_wakeup(self) -> bool:
        """논블로킹 — 큐에 쌓인 청크 하나를 소비해 탐지 여부 반환."""
        if self.audio_queue.empty():
            return False

        chunk = self.audio_queue.get_nowait()

        # 감지 직후 cooldown 중이면 프레임 소비만 하고 판단 건너뜀
        if self._cooldown > 0:
            self._cooldown -= 1
            self.audio_features(chunk)
            self._chunks_processed += 1
            return False

        confidence = self._get_confidence(chunk)

        if confidence >= self.threshold:
            self._consecutive += 1
            if self._consecutive >= REQUIRED_CONSECUTIVE:
                self._consecutive = 0
                self._cooldown = COOLDOWN_CHUNKS
                print(f"[WakeWord] '두비' 감지 (confidence={confidence:.3f})")
                return True
        else:
            self._consecutive = 0

        return False

    def wait_for_wakeword(self) -> None:
        """블로킹 — "두비야"가 감지될 때까지 대기 후 리턴."""
        print("[WakeWord] 대기 중... '두비야'라고 말해주세요. ('두비' 구간 감지)")
        self.start_stream()
        try:
            while self._running:
                if self.audio_queue.empty():
                    time.sleep(0.02)
                    continue
                if self.is_wakeup():
                    return
        finally:
            self.stop_stream()


# ------------------------------------------------------------------ #
# 단독 실행 테스트
# ------------------------------------------------------------------ #

if __name__ == "__main__":
    import sys

    model_path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_MODEL_PATH
    threshold = float(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_THRESHOLD

    ww = WakeupWord(model_path=model_path, threshold=threshold)
    print("Ctrl+C 로 종료합니다.\n")
    count = 0
    try:
        while True:
            ww.wait_for_wakeword()
            count += 1
            print(f"[{count}회] 웨이크워드 감지 — 명령을 말씀하세요.\n")
    except KeyboardInterrupt:
        print(f"\n종료합니다. (총 {count}회 감지)")
