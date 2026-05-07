"""
두비야 웨이크워드 모델 학습 스크립트

AudioFeatures(openWakeWord) 로 임베딩 추출 →
GradientBoostingClassifier(sklearn) 로 이진 분류 →
models/doobya.pkl 저장

Requirements (openWakeWord 설치 시 이미 포함):
    scikit-learn, joblib, scipy, numpy

Usage:
    python train_wakeword.py
"""

import wave
import numpy as np
import joblib
import openwakeword
from pathlib import Path
from sklearn.ensemble import GradientBoostingClassifier
from sklearn.model_selection import train_test_split
from sklearn.metrics import classification_report
from openwakeword.utils import AudioFeatures

SAMPLE_RATE = 16000
CHUNK_SIZE = 1280       # 80ms per chunk — openWakeWord 표준
N_FEATURE_FRAMES = 16   # 학습/추론 공통 feature window 크기
FEATURE_DIM = N_FEATURE_FRAMES * 96  # 1536-dim vector

MODEL_SAVE_PATH = "models/doobE.pkl"


def load_wav_int16(filepath: str) -> np.ndarray:
    """16kHz 모노 WAV 파일을 int16 numpy 배열로 읽기."""
    with wave.open(filepath, "rb") as wf:
        if wf.getnchannels() != 1:
            raise ValueError(f"{filepath}: 모노 파일만 지원합니다.")
        if wf.getframerate() != SAMPLE_RATE:
            raise ValueError(f"{filepath}: {wf.getframerate()}Hz → 16000Hz 변환 필요.")
        raw = wf.readframes(wf.getnframes())
    return np.frombuffer(raw, dtype=np.int16)


def extract_feature_vector(filepath: str, audio_features: AudioFeatures) -> np.ndarray | None:
    """
    하나의 WAV 파일에서 (N_FEATURE_FRAMES, 96) 임베딩을 추출하고 1D로 flatten.

    학습과 추론이 동일한 스트리밍 파이프라인을 공유하기 위해
    실제 탐지와 동일하게 1280-sample 청크 단위로 피드합니다.
    """
    audio_features.reset()

    try:
        audio = load_wav_int16(filepath)
    except Exception as e:
        print(f"  로드 실패 {Path(filepath).name}: {e}")
        return None

    for i in range(0, len(audio), CHUNK_SIZE):
        chunk = audio[i : i + CHUNK_SIZE]
        if len(chunk) < CHUNK_SIZE:
            chunk = np.pad(chunk, (0, CHUNK_SIZE - len(chunk)))
        audio_features(chunk)

    features = audio_features.get_features(n_feature_frames=N_FEATURE_FRAMES)  # (1, 16, 96)

    if features.shape[1] < N_FEATURE_FRAMES:
        return None

    return features.reshape(-1)  # (1536,)


def load_dataset(positive_dir: str, negative_dir: str):
    """두 클래스의 모든 WAV 파일에서 feature matrix (X, y) 구성."""
    audio_features = AudioFeatures()
    X, y = [], []

    for label, data_dir in [(1, positive_dir), (0, negative_dir)]:
        tag = "POSITIVE" if label == 1 else "NEGATIVE"
        files = sorted(Path(data_dir).glob("*.wav"))
        print(f"  [{tag}] {len(files)}개 파일 처리 중...")

        ok, skip = 0, 0
        for fp in files:
            vec = extract_feature_vector(str(fp), audio_features)
            if vec is not None:
                X.append(vec)
                y.append(label)
                ok += 1
            else:
                skip += 1

        print(f"    성공: {ok}개, 스킵: {skip}개")

    return np.array(X, dtype=np.float32), np.array(y, dtype=np.int32)


def main() -> None:
    print("\n두비야 웨이크워드 모델 학습\n")
    openwakeword.utils.download_models()  # melspectrogram.onnx, embedding_model.onnx 확인

    positive_dir = "data/positive"
    negative_dir = "data/negative"
    Path("models").mkdir(exist_ok=True)

    pos_count = len(list(Path(positive_dir).glob("*.wav")))
    neg_count = len(list(Path(negative_dir).glob("*.wav")))

    if pos_count < 10:
        print(f"positive 샘플 부족: {pos_count}개 (최소 10개)")
        print("  python collect_samples.py --mode positive")
        print("  python generate_tts.py")
        return

    if neg_count < 10:
        print(f"negative 샘플 부족: {neg_count}개 (최소 10개)")
        print("  python collect_samples.py --mode negative")
        return

    print("데이터 로딩 및 임베딩 추출 중...")
    X, y = load_dataset(positive_dir, negative_dir)
    print(f"\n총 {len(X)}개 샘플  (pos={y.sum()}, neg={(y == 0).sum()})")

    if len(np.unique(y)) < 2:
        print("두 클래스가 모두 필요합니다.")
        return

    X_train, X_test, y_train, y_test = train_test_split(
        X, y, test_size=0.2, random_state=42, stratify=y
    )

    print("\n모델 학습 중 (GradientBoostingClassifier)...")
    clf = GradientBoostingClassifier(
        n_estimators=100,
        max_depth=4,
        learning_rate=0.1,
        subsample=0.8,
        random_state=42,
    )
    clf.fit(X_train, y_train)

    y_pred = clf.predict(X_test)
    print("\n평가 결과:")
    print(classification_report(y_test, y_pred, target_names=["negative", "positive"]))

    joblib.dump(clf, MODEL_SAVE_PATH)
    print(f"모델 저장 완료: {MODEL_SAVE_PATH}")
    print(f"\n다음 단계: wakeup_word.py 에서 model_path='{MODEL_SAVE_PATH}' 로 사용하세요.")


if __name__ == "__main__":
    main()
