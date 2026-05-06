"""Manage_jog_stt.py — 음성으로 공정 step 좌표 이동 (V5)

V5 핵심 변경 (V4 대비):
  • 한글 숫자(일/이/삼/…) 인식 제거 → 영문 숫자(원/투/…) + 아라비아 숫자만
    이유: '이/일/사' 같은 글자가 한국어 조사로 쓰일 때 false positive 발생 회피
  • 모든 명령(이동/정지/그리퍼/무시) 인식 즉시 lbl_parsed 라벨 색·텍스트 갱신
    (이전엔 이동 명령만 갱신 → 정지/그리퍼는 로그만 보임)

기존 기능:
  • STT 모드 ON 시 VAD 로 발화 단위 자동 분리 (마이크 연속 청취)
  • "X 앤 Y" 패턴 발화 → prosessX.stepY 로 이동 ('포즈' prefix 불필요)
  • 두 숫자 사이의 짧은(1~3자) 글자/조사는 모두 connector 로 인식
    (앤/and/포인트/, /. /은/는/도/M/N/&/에서/부터 등 매우 광범위)
  • "스톱" / "멈춰" → motion/move_stop + 큐 리셋
  • "오픈" / "클로즈" → gripper_open / gripper_close
  • 등록된 사용자 목소리만 인식 (resemblyzer 우선)

이동 명령 예시 (V5 — 영문 숫자만):
    "원 앤 원"      → prosess1.step1
    "원 앤 투"      → prosess1.step2
    "투 앤 원"      → prosess2.step1
    "1 앤 2"        → prosess1.step2  (숫자 OK)
    "1, 7"          → prosess1.step7  (어떤 짧은 글자도 connector)
    "포즈 원 앤 원" → prosess1.step1  ('포즈' 가 있어도 OK)

이전 한글 숫자 표현 (현재 미지원):
    "일 앤 이"      → ⏭ 인식 안 됨 (영문 숫자만)
    "포즈 일 앤 이" → ⏭ 인식 안 됨

화자 검증:
    🎙 "내 목소리 등록" 버튼 → 5초 녹음 → spectral feature 추출 → voice_profile.npy 저장
    이후 모든 발화는 등록 음성과 cosine similarity 비교 — 임계값 이상이면 처리
    (간이 알고리즘이라 100% 안 됨 — 임계값 조정 / 등록 재시도 가능. UI 우회 토글 제공)

의존성 (src/stt 와 동일):
    pip install openai python-dotenv sounddevice soundfile numpy
    OPENAI_API_KEY 는 src/stt/stt/.env 에서 로드.
"""
import os
import re
import sys
import queue
import tempfile
import threading
import time
from datetime import datetime
from pathlib import Path

import firebase_admin
from firebase_admin import credentials, db, _apps

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QGroupBox, QPlainTextEdit, QSpinBox,
    QCheckBox, QDoubleSpinBox,
)
from PySide6.QtCore import Qt, Signal, Slot

# ─── Firebase 키 / DB URL ────────────────────────────────────────────────────
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
JSON_KEY  = os.path.join(_THIS_DIR, 'config', 'serviceAccountKey.json')
DB_URL    = 'https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app'

# 화자 등록 프로파일 저장 위치
VOICE_PROFILE_PATH = os.path.join(_THIS_DIR, 'config', 'voice_profile.npy')

# ─── STT 의존성 lazy import ──────────────────────────────────────────────────
_STT_DEPS_OK = True
_STT_DEPS_ERR = ""
try:
    import numpy as np
    import sounddevice as sd
    import soundfile as sf
    from dotenv import load_dotenv
    _STT_ENV = Path(_THIS_DIR).parent.parent / "stt" / "stt" / ".env"
    if _STT_ENV.exists():
        load_dotenv(_STT_ENV)
    from openai import OpenAI
except ImportError as _e:
    _STT_DEPS_OK = False
    _STT_DEPS_ERR = str(_e)

# ─── 화자 인식 라이브러리 옵션 (resemblyzer — 강력한 deep speaker embedding) ──
# 미설치면 단순 spectral feature fallback. 정확도 차이 큼.
#   pip install resemblyzer librosa
_RESEMBLYZER_OK = False
try:
    from resemblyzer import VoiceEncoder, preprocess_wav
    _RESEMBLYZER_OK = True
except ImportError:
    pass

# ─── Whisper transcribe 시 어휘 힌트 (최소화) ───────────────────────────────
# 명령 나열형 prompt 는 무음/잡음 입력에서 Whisper 가 prompt 자체를 그대로 출력하는
# hallucination 을 일으킴 → 도메인 힌트만 짧게.  빈 문자열도 가능 (정확도 약간 저하).
WHISPER_PROMPT = "한국어 음성 명령. 숫자."


# ─── 한글 숫자 → 아라비아 변환 사전 ─────────────────────────────────────────
KOR_NUM = {
    '영': 0, '공': 0,
    '일': 1, '이': 2, '삼': 3, '사': 4, '오': 5,
    '육': 6, '칠': 7, '팔': 8, '구': 9, '십': 10,
    '십일': 11, '십이': 12, '십삼': 13, '십사': 14, '십오': 15,
    '십육': 16, '십칠': 17, '십팔': 18, '십구': 19, '이십': 20,
    '이십일': 21, '이십이': 22, '이십삼': 23, '이십사': 24, '이십오': 25,
    '이십육': 26, '이십칠': 27, '이십팔': 28, '이십구': 29, '삼십': 30,
    '삼십일': 31, '삼십이': 32, '삼십삼': 33, '삼십사': 34, '삼십오': 35,
    '삼십육': 36, '삼십칠': 37, '삼십팔': 38, '삼십구': 39, '사십': 40,
    '사십일': 41, '사십이': 42, '사십삼': 43, '사십사': 44, '사십오': 45,
    '사십육': 46, '사십칠': 47, '사십팔': 48, '사십구': 49,
}

# 영어 숫자의 한글 발음 (one→원, two→투 …)
ENG_KOR_NUM = {
    '제로': 0,
    '원': 1, '투': 2, '쓰리': 3, '쓰뤼': 3, '쓰리이': 3,
    '포': 4, '포어': 4,
    '파이브': 5, '파이프': 5,
    '식스': 6, '씩스': 6,
    '세븐': 7, '쎄븐': 7,
    '에이트': 8, '에잇': 8,
    '나인': 9, '나잇': 9,
    '텐': 10,
    '일레븐': 11, '엘레븐': 11,
    '트웰브': 12, '투웰브': 12,
    '써틴': 13, '쎄틴': 13,
    '포틴': 14, '폴틴': 14,
    '피프틴': 15, '필프틴': 15,
    '식스틴': 16, '씩스틴': 16,
    '세븐틴': 17, '쎄븐틴': 17,
    '에이틴': 18, '에잇틴': 18,
    '나인틴': 19,
    '트웬티': 20, '투웬티': 20,
    '써티': 30, '쎄티': 30,
    '포티': 40, '폴티': 40,
}

# 명령 키워드 (파싱 시 제거 후 숫자 추출)
# "앤"(=and), "과", "와" 같은 연결사도 제거 → "포즈 원 앤 원" → 숫자 1, 1 만 남음.
COMMAND_KEYWORDS = [
    '포즈', '포인트', '무브', '다시', '앤', '과', '와',
    'pose', 'point', 'move', 'step', '공정', 'and',
]

STOP_KEYWORDS = ('멈춰', '멈춰요', '정지', '스톱', 'stop', '멈춤')

# 그리퍼 음성 명령 — 다양한 발음/오인식 변형 포함
OPEN_KEYWORDS  = ('오픈', 'open', '오픈해', '열어', '열어줘', '열기')
CLOSE_KEYWORDS = ('클로즈', 'close', '클로스', '클로스즈', '닫아', '닫아줘', '닫기')


def parse_pose_command(text: str):
    """텍스트에서 'X 앤 Y' 패턴을 추출 → (proc_n, step_m, has_move).

    엄격 매칭: 숫자 두 개가 connector(앤/and/포인트/point/다시/과/와) 로
    이어진 경우만 유효. 무관한 발화에서 우연히 숫자만 두 개 들어가도 이동 안 함.

    한글 / 한글-영어(원·투·…) / 아라비아 숫자 모두 지원.

    구현 주의: '포인트' 의 '포' 가 ENG_KOR_NUM 의 '포'(=4) 로 잘못 치환되는 것을
    방지하기 위해 connector 들을 먼저 placeholder 로 보호 → 숫자 변환 → 매칭.
    """
    if not text:
        return None, None, False

    has_move = bool(re.search(r'무브|move', text, re.IGNORECASE))

    # 1) connector 들을 placeholder 로 미리 치환 (숫자 변환 충돌 방지)
    CONNECTOR_PLACEHOLDERS = [
        ('앤',     ' __CONN__ '),
        ('and',    ' __CONN__ '),
        ('포인트', ' __CONN__ '),
        ('point',  ' __CONN__ '),
        ('다시',   ' __CONN__ '),
        ('과',     ' __CONN__ '),
        ('와',     ' __CONN__ '),
        ('에서',   ' __CONN__ '),  # Whisper 오인식 fallback (예: "1에서 10")
        ('부터',   ' __CONN__ '),
    ]
    cleaned = text
    for kw, placeholder in CONNECTOR_PLACEHOLDERS:
        cleaned = re.sub(re.escape(kw), placeholder, cleaned, flags=re.IGNORECASE)

    # 2) 명령 동사 제거 (포즈 / 무브 / pose / move / step / 공정)
    NON_CONNECTORS = ['포즈', '무브', 'pose', 'move', 'step', '공정']
    for kw in NON_CONNECTORS:
        cleaned = re.sub(re.escape(kw), ' ', cleaned, flags=re.IGNORECASE)

    # connector 매칭 패턴: 두 숫자 사이가
    #   (a) __CONN__ + 선택적 공백 (정상 connector — 앤/and/포인트/...)
    #   (b) 1~3 글자 짧은 비숫자 비공백 sequence + 선택적 공백 (조사/구두점 등)
    #   (c) 최소 1개 이상 공백 — 예: "원 나인"→"1 9" / "1 14"
    # ★ "114" 같이 두 숫자가 공백 없이 붙은 경우는 매칭 안 됨 → compressed split 으로 처리
    # 일상 대화의 우연 일치는 proc_n/step_m 범위 검증 + DB 검증으로 차단.
    PATTERN = r'(\d+)(?:\s*(?:__CONN__|[^\d\s]{1,3})\s*|\s+)(\d+)'

    # 3) Match BEFORE Korean number conversion — "1이 7", "1은 7" 같이 한글이 조사로
    #    쓰이는 경우 처리 (이/는 등이 KOR_NUM 변환되어버리면 connector 가 사라짐)
    m = re.search(PATTERN, cleaned)
    if m:
        try:
            return int(m.group(1)), int(m.group(2)), has_move
        except ValueError:
            pass

    # 4) 영어식 한글 숫자 → 숫자 (긴 단어 먼저).
    # 사용자 요청: 한글 숫자(일/이/삼/…) 는 인식하지 않음. 한국어 조사 충돌 회피
    # ('이/일/사' 등이 조사로 쓰일 때 잘못 변환되어 false positive 발생) +
    # 명령은 영문 숫자(원/투/쓰리/…) 또는 아라비아 숫자(1/2/3/…) 만 사용.
    for w in sorted(ENG_KOR_NUM.keys(), key=len, reverse=True):
        cleaned = cleaned.replace(w, ' ' + str(ENG_KOR_NUM[w]) + ' ')

    # 5) Match AFTER ENG_KOR_NUM 변환 — "원 앤 원" 같은 영문 표현 처리
    m = re.search(PATTERN, cleaned)
    if m:
        try:
            return int(m.group(1)), int(m.group(2)), has_move
        except ValueError:
            pass

    # 6) 압축된 단일 숫자 분할 — Whisper 가 "원 포틴" 을 "114" 로 붙여 출력한 경우.
    # cleaned 안에 숫자가 정확히 하나, 2자리 이상 → 분할 시도.
    # 규칙: 앞에서부터 분할 가능한 첫 위치에서 proc_n ∈ [1,40], step_m ≥ 1 인 짝 채택.
    # → (1, 14) 우선 (proc_n 한자리 우선), 안 되면 (11, 4) 등 시도.
    all_nums = re.findall(r'\d+', cleaned)
    if len(all_nums) == 1 and len(all_nums[0]) >= 2:
        s = all_nums[0]
        for split_at in range(1, len(s)):
            try:
                a = int(s[:split_at])
                b = int(s[split_at:])
            except ValueError:
                continue
            if 1 <= a <= 40 and b >= 1:
                return a, b, has_move

    return None, None, has_move


# ─── 화자 검증 ───────────────────────────────────────────────────────────────
# 1순위: resemblyzer (사전학습 deep encoder, 256-dim, 같은 화자 0.7+ vs 다른 0.5-)
# 2순위: 단순 spectral fingerprint (numpy 만, 정확도 낮아 보조용)
N_FREQ_BANDS = 32
_voice_encoder = None      # resemblyzer VoiceEncoder 싱글톤

def _get_voice_encoder():
    global _voice_encoder
    if _voice_encoder is None and _RESEMBLYZER_OK:
        try:
            _voice_encoder = VoiceEncoder()
        except Exception:
            pass
    return _voice_encoder


def extract_voice_features(audio_int16, sr: int = 16000):
    """오디오 → speaker embedding (L2 normalized).

    resemblyzer 가 있으면 → 256-dim deep embedding (정확도 높음).
    없으면 → 32-dim spectral 평균 (정확도 낮음, 보조용).
    """
    if not _STT_DEPS_OK or audio_int16 is None or len(audio_int16) == 0:
        return None

    # mono float32 [-1, 1]
    audio = audio_int16.astype(np.float32) / 32768.0
    if audio.ndim > 1:
        audio = audio.mean(axis=1)

    # ── 1순위: resemblyzer ──
    enc = _get_voice_encoder()
    if enc is not None:
        try:
            wav = preprocess_wav(audio.astype(np.float32), source_sr=sr)
            emb = enc.embed_utterance(wav)
            nrm = np.linalg.norm(emb)
            return emb / nrm if nrm > 1e-8 else emb
        except Exception:
            pass

    # ── 2순위: 단순 spectral ──
    frame_len = int(sr * 0.025)
    hop = int(sr * 0.010)
    if len(audio) < frame_len:
        return np.zeros(N_FREQ_BANDS, dtype=np.float32)
    win = np.hanning(frame_len)
    specs = []
    for start in range(0, len(audio) - frame_len, hop):
        frame = audio[start:start + frame_len] * win
        specs.append(np.abs(np.fft.rfft(frame)))
    if not specs:
        return np.zeros(N_FREQ_BANDS, dtype=np.float32)
    mean_spec = np.mean(specs, axis=0)
    band_size = max(1, len(mean_spec) // N_FREQ_BANDS)
    bands = [
        np.mean(mean_spec[i * band_size:
                          (i + 1) * band_size if i < N_FREQ_BANDS - 1
                          else len(mean_spec)])
        for i in range(N_FREQ_BANDS)
    ]
    feat = np.array(bands, dtype=np.float32)
    nrm = np.linalg.norm(feat)
    return feat / nrm if nrm > 1e-8 else feat


def cosine_similarity(a, b):
    if a is None or b is None:
        return 0.0
    if a.shape != b.shape:
        # encoder 변경 시 차원 불일치 → 0 으로 처리 (재등록 유도)
        return 0.0
    return float(np.dot(a, b))


# ─── Firebase init ──────────────────────────────────────────────────────────
def init_firebase():
    if not _apps:
        if not os.path.exists(JSON_KEY):
            raise FileNotFoundError(f"Firebase 키 없음: {JSON_KEY}")
        firebase_admin.initialize_app(
            credentials.Certificate(JSON_KEY), {'databaseURL': DB_URL})
    return db.reference('factory_operations')


# ─── UI ─────────────────────────────────────────────────────────────────────
class JogSTTUI(QWidget):
    """음성 → 공정 step 이동 (V2) — VAD 연속 청취 + 화자 검증."""

    transcribed_sig    = Signal(str, float)   # (텍스트, 화자 일치도)
    parsed_sig         = Signal(int, int)     # (proc_n, step_m)  — 이동 명령용
    parsed_text_sig    = Signal(str, str)     # (label_text, color_hex) — 모든 명령 즉시 표시용
    log_sig            = Signal(str)
    status_sig         = Signal(str)
    enroll_done_sig    = Signal(bool, str)    # (성공여부, 메시지)

    SAMPLE_RATE = 16000
    # VAD 파라미터
    VAD_FRAME_MS         = 50
    VAD_RMS_THRESHOLD    = 500
    VAD_SILENCE_FRAMES   = 16   # 50ms × 16 = 0.8s 침묵 → 발화 종료
    VAD_MIN_SPEECH_MS    = 400
    VAD_MAX_SPEECH_MS    = 6000
    ENROLL_DURATION_SEC  = 5

    def __init__(self, parent=None):
        super().__init__(parent)
        self.factory_ref = init_firebase()

        self._stop_event = threading.Event()
        self._vad_thread = None
        self._proc_thread = None
        self._utter_queue = queue.Queue()    # VAD → processor 발화 audio 전달
        self._voice_profile = self._load_voice_profile()

        # 이동 스레드 추적 — movel 을 백그라운드로 돌려야 _processor_loop 가 안 멈춤.
        # 안 그러면 movel 진행 중에 "멈춰" 발화가 큐에 쌓여만 있고 처리 안 됨.
        self._move_thread = None
        self._is_moving = False
        self._abort_flag = threading.Event()   # 멈춰 발화 시 set → 다음 사이클 스킵

        self._build_ui()
        self.transcribed_sig.connect(self._on_transcribed)
        self.parsed_sig.connect(self._on_parsed)
        self.parsed_text_sig.connect(self._on_parsed_text)
        self.log_sig.connect(self._log)
        self.status_sig.connect(self._set_status)
        self.enroll_done_sig.connect(self._on_enroll_done)

        self._update_voice_profile_label()

    # ── 화자 프로파일 I/O ────────────────────────────────────────────────
    def _load_voice_profile(self):
        if not _STT_DEPS_OK:
            return None
        if not os.path.exists(VOICE_PROFILE_PATH):
            return None
        try:
            return np.load(VOICE_PROFILE_PATH)
        except Exception:
            return None

    def _save_voice_profile(self, profile):
        os.makedirs(os.path.dirname(VOICE_PROFILE_PATH), exist_ok=True)
        np.save(VOICE_PROFILE_PATH, profile)

    # ── UI 구성 ──────────────────────────────────────────────────────────
    def _build_ui(self):
        outer = QVBoxLayout(self)

        header = QLabel('🎤 음성으로 공정 step 이동 — "X 앤 Y"')
        header.setStyleSheet(
            "font-size: 16px; font-weight: bold; color: white;"
            " background: #1F4E79; padding: 10px;")
        header.setAlignment(Qt.AlignCenter)
        outer.addWidget(header)

        hint = QLabel(
            "• 이동: \"원 앤 원\" → prosess1.step1   ·   \"투 앤 쓰리\" → prosess2.step3\n"
            "• 숫자: 영문(원/투/쓰리/…) 또는 아라비아(1/2/…). 한글 숫자 일/이/삼은 미지원\n"
            "• connector: 두 숫자 사이의 모든 짧은(1~3자) 글자 (앤/조사/구두점 모두 OK)\n"
            "• 정지: \"스톱\" / \"멈춰\" → motion/move_stop + 큐 리셋 (이동 중에도 즉시)\n"
            "• 그리퍼: \"오픈\" / \"open\" → 열기   ·   \"클로즈\" / \"close\" → 닫기\n"
            "• 모든 명령 인식 시 파싱 결과 라벨이 색깔과 함께 즉시 갱신됨\n"
            "• 등록된 본인 목소리만 인식 — 우측 \"내 목소리 등록\" 으로 사전 등록 필요")
        hint.setStyleSheet(
            "color: #555; font-size: 11px; padding: 6px;"
            " background: #FCF3CF; border-left: 4px solid #F39C12;")
        outer.addWidget(hint)

        # 토글 + 화자 등록 + 옵션
        bar = QHBoxLayout()
        self.btn_toggle = QPushButton("🎤 STT 모드 ON")
        self.btn_toggle.setCheckable(True)
        self.btn_toggle.setFixedHeight(50)
        self.btn_toggle.setStyleSheet(
            "QPushButton { background: #95A5A6; color: white;"
            " font-size: 16px; font-weight: bold; padding: 8px 16px; }"
            " QPushButton:checked { background: #C0392B; }")
        self.btn_toggle.clicked.connect(self._on_toggle)
        bar.addWidget(self.btn_toggle)

        self.btn_enroll = QPushButton("🎙 내 목소리 등록 (5초)")
        self.btn_enroll.setFixedHeight(50)
        self.btn_enroll.setStyleSheet(
            "QPushButton { background: #2874A6; color: white;"
            " font-size: 13px; font-weight: bold; padding: 6px 14px; }"
            " QPushButton:hover { background: #1B4F72; }"
            " QPushButton:disabled { background: #BDC3C7; }")
        self.btn_enroll.clicked.connect(self._on_enroll_clicked)
        bar.addWidget(self.btn_enroll)

        bar.addSpacing(10)
        bar.addWidget(QLabel("화자 임계값:"))
        self.spin_match_thresh = QDoubleSpinBox()
        self.spin_match_thresh.setRange(0.30, 0.99)
        self.spin_match_thresh.setSingleStep(0.05)
        # resemblyzer 사용 시 0.70 (deep embedding 은 0.6~0.8 가 자연 범위)
        # 단순 spectral 사용 시 0.95 (대부분 0.9+ 라 강한 임계값 필요)
        self.spin_match_thresh.setValue(0.70 if _RESEMBLYZER_OK else 0.95)
        self.spin_match_thresh.setDecimals(2)
        self.spin_match_thresh.setFixedHeight(40)
        bar.addWidget(self.spin_match_thresh)

        self.chk_skip_speaker = QCheckBox("화자 검증 우회")
        self.chk_skip_speaker.setToolTip("체크 시 등록된 화자와 무관하게 모든 발화 처리")
        bar.addWidget(self.chk_skip_speaker)

        bar.addSpacing(10)
        bar.addWidget(QLabel("VAD 임계값:"))
        self.spin_vad_thresh = QSpinBox()
        self.spin_vad_thresh.setRange(100, 5000)
        self.spin_vad_thresh.setSingleStep(100)
        self.spin_vad_thresh.setValue(self.VAD_RMS_THRESHOLD)
        self.spin_vad_thresh.setFixedHeight(40)
        self.spin_vad_thresh.setToolTip(
            "RMS 임계값 — 큰 값일수록 가까이 큰 소리만 감지 (멀리/주변 잡음 무시)\n"
            "기본 500, 잡음 환경에선 1500~3000 권장")
        bar.addWidget(self.spin_vad_thresh)

        bar.addStretch(1)
        outer.addLayout(bar)

        # 화자 인식 엔진 상태
        engine_lbl = QLabel(
            f"🔊 화자 인식 엔진: {'✅ resemblyzer (deep embedding 256-dim)' if _RESEMBLYZER_OK else '⚠ 단순 spectral (정확도 낮음 — pip install resemblyzer 권장)'}")
        engine_lbl.setStyleSheet(
            "padding: 4px 10px; font-size: 11px;"
            f" color: {'#1E8449' if _RESEMBLYZER_OK else '#B7950B'};"
            " background: #FCF3CF; border-radius: 4px;")
        outer.addWidget(engine_lbl)

        # 화자 프로파일 상태
        self.lbl_voice_profile = QLabel("(화자 프로파일 미등록)")
        self.lbl_voice_profile.setStyleSheet(
            "padding: 6px 10px; font-size: 12px; color: #C0392B;"
            " background: #FADBD8; border-radius: 4px;")
        outer.addWidget(self.lbl_voice_profile)

        # 인식 상태
        info_box = QGroupBox("📡 인식 상태")
        info_lay = QVBoxLayout(info_box)
        info_lay.addWidget(QLabel("최근 발화 (transcribe + 화자 일치도):"))
        self.lbl_text = QLabel("(아직 없음)")
        self.lbl_text.setStyleSheet(
            "padding: 10px; background: #FCF3CF; font-size: 14px;"
            " border: 1px solid #F39C12; border-radius: 4px;")
        self.lbl_text.setWordWrap(True)
        self.lbl_text.setMinimumHeight(40)
        info_lay.addWidget(self.lbl_text)

        info_lay.addWidget(QLabel("파싱 결과:"))
        self.lbl_parsed = QLabel("(파싱 대기)")
        self.lbl_parsed.setStyleSheet(
            "padding: 10px; background: #D5F5E3; font-size: 14px; font-weight: bold;"
            " border: 1px solid #27AE60; border-radius: 4px;")
        self.lbl_parsed.setMinimumHeight(40)
        info_lay.addWidget(self.lbl_parsed)
        outer.addWidget(info_box)

        # 로그
        log_box = QGroupBox("📋 실행 로그")
        log_lay = QVBoxLayout(log_box)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setStyleSheet(
            "background: #263238; color: #80CBC4;"
            " font-family: Consolas; font-size: 11px;")
        log_lay.addWidget(self.log)
        outer.addWidget(log_box, stretch=1)

        # 상태바
        self.status_lbl = QLabel("대기 중 — STT 모드 OFF")
        self.status_lbl.setStyleSheet(
            "background: #ECF0F1; color: #2C3E50; padding: 6px;"
            " font-family: Consolas; font-size: 11px;")
        outer.addWidget(self.status_lbl)

    def _update_voice_profile_label(self):
        if self._voice_profile is None:
            self.lbl_voice_profile.setText(
                "❌ 화자 프로파일 미등록 — 우측 '🎙 내 목소리 등록' 클릭")
            self.lbl_voice_profile.setStyleSheet(
                "padding: 6px 10px; font-size: 12px; color: #C0392B;"
                " background: #FADBD8; border-radius: 4px;")
        else:
            self.lbl_voice_profile.setText(
                f"✅ 화자 프로파일 등록됨 (dim={len(self._voice_profile)})  ·  "
                f"파일: {os.path.relpath(VOICE_PROFILE_PATH, _THIS_DIR)}")
            self.lbl_voice_profile.setStyleSheet(
                "padding: 6px 10px; font-size: 12px; color: #1E8449;"
                " background: #D5F5E3; border-radius: 4px;")

    # ── 화자 등록 ────────────────────────────────────────────────────────
    @Slot()
    def _on_enroll_clicked(self):
        if not _STT_DEPS_OK:
            self._log(f"❌ 의존성 미설치: {_STT_DEPS_ERR}")
            return
        self.btn_enroll.setEnabled(False)
        self.btn_toggle.setEnabled(False)
        self._set_status(f"🎙 내 목소리 등록 중 ({self.ENROLL_DURATION_SEC}초)...")
        self._log("🎙 화자 등록 녹음 시작 — 자연스럽게 말씀해 주세요")

        def _run():
            try:
                audio = sd.rec(int(self.ENROLL_DURATION_SEC * self.SAMPLE_RATE),
                               samplerate=self.SAMPLE_RATE,
                               channels=1, dtype='int16')
                sd.wait()
                # mono int16 array
                if audio.ndim > 1:
                    audio = audio[:, 0]
                feat = extract_voice_features(audio, self.SAMPLE_RATE)
                self._save_voice_profile(feat)
                self._voice_profile = feat
                self.enroll_done_sig.emit(
                    True, f"등록 완료 — feature dim={len(feat)}")
            except Exception as e:
                self.enroll_done_sig.emit(False, f"등록 실패: {e!r}")
        threading.Thread(target=_run, daemon=True).start()

    @Slot(bool, str)
    def _on_enroll_done(self, ok, msg):
        self.btn_enroll.setEnabled(True)
        self.btn_toggle.setEnabled(True)
        if ok:
            self._log(f"✅ {msg}")
            self._set_status(f"✅ 화자 등록 완료 — STT 모드 ON 가능")
        else:
            self._log(f"❌ {msg}")
            self._set_status(f"❌ {msg}")
        self._update_voice_profile_label()

    # ── STT 모드 토글 ────────────────────────────────────────────────────
    @Slot()
    def _on_toggle(self):
        if self.btn_toggle.isChecked():
            # ON 게이트
            if not _STT_DEPS_OK:
                self.btn_toggle.setChecked(False)
                msg = (f"❌ STT 의존성 미설치: {_STT_DEPS_ERR}\n"
                       f"   pip install numpy sounddevice soundfile python-dotenv openai\n"
                       f"   sudo apt install libsndfile1")
                self._log(msg)
                self._set_status(f"❌ 의존성 미설치")
                return
            if not os.environ.get('OPENAI_API_KEY'):
                self.btn_toggle.setChecked(False)
                self._log("❌ OPENAI_API_KEY 없음 — stt/stt/.env 에 설정")
                self._set_status("❌ OPENAI_API_KEY 미설정")
                return
            if self._voice_profile is None and not self.chk_skip_speaker.isChecked():
                self.btn_toggle.setChecked(False)
                self._log("❌ 화자 프로파일 미등록 — '🎙 내 목소리 등록' 먼저 / 또는 '화자 검증 우회' 체크")
                self._set_status("❌ 화자 프로파일 미등록")
                return

            self.btn_toggle.setText("🛑 STT 모드 OFF (듣는 중...)")
            self.btn_enroll.setEnabled(False)
            self._stop_event.clear()
            self._abort_flag.clear()   # 새 세션 — 이전 abort 잔여 플래그 제거
            # 큐 비우기
            while not self._utter_queue.empty():
                try: self._utter_queue.get_nowait()
                except queue.Empty: break
            self._vad_thread  = threading.Thread(target=self._vad_loop, daemon=True)
            self._proc_thread = threading.Thread(target=self._processor_loop, daemon=True)
            self._vad_thread.start()
            self._proc_thread.start()
            self._log("🎤 STT 모드 ON — VAD 연속 청취 시작")
            self._set_status("🎤 STT 모드 ON — 발화 대기")
        else:
            self.btn_toggle.setText("🎤 STT 모드 ON")
            self.btn_enroll.setEnabled(True)
            self._stop_event.set()
            self._log("🛑 STT 모드 종료 요청")
            self._set_status("🛑 정지 중...")

    # ── VAD 연속 청취 ────────────────────────────────────────────────────
    def _vad_loop(self):
        """sounddevice InputStream + RMS 기반 VAD 로 발화 자동 분리.
        발화가 끝날 때마다 _utter_queue 에 numpy int16 audio 적재."""
        SR = self.SAMPLE_RATE
        frame_samples = int(SR * self.VAD_FRAME_MS / 1000)
        min_frames = int(self.VAD_MIN_SPEECH_MS / self.VAD_FRAME_MS)
        max_frames = int(self.VAD_MAX_SPEECH_MS / self.VAD_FRAME_MS)
        silence_target = self.VAD_SILENCE_FRAMES

        speech_buf = []
        silence_count = 0
        in_speech = False
        speech_frames = 0

        def _on_audio_block(indata, frames, time_info, status):
            nonlocal speech_buf, silence_count, in_speech, speech_frames
            if self._stop_event.is_set():
                raise sd.CallbackStop
            chunk = indata[:, 0].astype(np.float32) if indata.ndim > 1 else indata.astype(np.float32)
            rms = float(np.sqrt(np.mean(chunk * chunk)))
            # 사용자가 UI 에서 조정한 임계값 우선 사용 (실시간 반영)
            threshold = float(self.spin_vad_thresh.value()) if hasattr(self, 'spin_vad_thresh') else self.VAD_RMS_THRESHOLD
            is_speech = rms > threshold

            if is_speech:
                speech_buf.append(chunk.astype(np.int16))
                silence_count = 0
                speech_frames += 1
                in_speech = True
                if speech_frames >= max_frames:
                    self._utter_queue.put(np.concatenate(speech_buf))
                    speech_buf, silence_count, in_speech, speech_frames = [], 0, False, 0
            else:
                if in_speech:
                    speech_buf.append(chunk.astype(np.int16))
                    silence_count += 1
                    if silence_count >= silence_target:
                        if speech_frames >= min_frames:
                            self._utter_queue.put(np.concatenate(speech_buf))
                        speech_buf, silence_count, in_speech, speech_frames = [], 0, False, 0

        try:
            with sd.InputStream(samplerate=SR, channels=1, dtype='int16',
                                blocksize=frame_samples,
                                callback=_on_audio_block):
                while not self._stop_event.is_set():
                    time.sleep(0.05)
        except sd.CallbackStop:
            pass
        except Exception as e:
            self.log_sig.emit(f"❌ VAD 루프 예외: {e!r}")
            self.status_sig.emit(f"❌ VAD: {e}")

    # ── 발화 처리 (transcribe + 화자 검증 + 명령 실행) ─────────────────
    def _processor_loop(self):
        try:
            client = OpenAI()
        except Exception as e:
            self.log_sig.emit(f"❌ OpenAI 클라이언트 실패: {e!r}")
            return

        while not self._stop_event.is_set():
            try:
                audio = self._utter_queue.get(timeout=0.5)
            except queue.Empty:
                continue
            try:
                self._handle_utterance(client, audio)
            except Exception as e:
                self.log_sig.emit(f"❌ 발화 처리 예외: {e!r}")

    def _handle_utterance(self, client, audio):
        # 1) 화자 검증 (옵션)
        sim = 1.0
        if (self._voice_profile is not None
                and not self.chk_skip_speaker.isChecked()):
            feat = extract_voice_features(audio, self.SAMPLE_RATE)
            sim = cosine_similarity(self._voice_profile, feat)
            thresh = float(self.spin_match_thresh.value())
            if sim < thresh:
                # 화자 불일치 — 무시 + 짧은 로그 (스팸 방지 위해 status 만)
                self.status_sig.emit(
                    f"⏭ 화자 불일치 (sim={sim:.3f} < {thresh:.2f})")
                return
        # 2) transcribe (별도 wav 임시 저장 → OpenAI 업로드)
        self.status_sig.emit("📝 transcribing…")
        tmp_path = None
        try:
            with tempfile.NamedTemporaryFile(suffix='.wav', delete=False) as tmp:
                tmp_path = tmp.name
            sf.write(tmp_path, audio, self.SAMPLE_RATE)
            with open(tmp_path, 'rb') as f:
                result = client.audio.transcriptions.create(
                    model='gpt-4o-transcribe', file=f, language='ko',
                    prompt=WHISPER_PROMPT)   # 어휘 힌트 — '포즈/포인트/무브' 인식률 향상
            text = (result.text or '').strip()
        except Exception as e:
            self.log_sig.emit(f"❌ transcribe 실패: {e!r}")
            return
        finally:
            if tmp_path and os.path.exists(tmp_path):
                try: os.unlink(tmp_path)
                except OSError: pass

        if not text:
            return

        self.transcribed_sig.emit(text, sim)

        # 3) "스톱/멈춰" 키워드 우선 — 진행 중 파싱·이동 모두 즉시 중단 + 큐 리셋
        if any(kw in text for kw in STOP_KEYWORDS):
            self.log_sig.emit(f"🛑 정지 명령 인식: '{text}' (sim={sim:.2f})")
            self.parsed_text_sig.emit("🛑 정지 + 큐 리셋", "#C0392B")
            self._abort_and_reset()
            return

        # 4) "오픈" / "클로즈" — 그리퍼 제어 명령
        if any(kw in text for kw in OPEN_KEYWORDS):
            self.log_sig.emit(f"🟢 그리퍼 열기 인식: '{text}' (sim={sim:.2f})")
            self.parsed_text_sig.emit("🟢 그리퍼 OPEN", "#27AE60")
            self._send_gripper_command('open')
            return
        if any(kw in text for kw in CLOSE_KEYWORDS):
            self.log_sig.emit(f"🔴 그리퍼 닫기 인식: '{text}' (sim={sim:.2f})")
            self.parsed_text_sig.emit("🔴 그리퍼 CLOSE", "#E67E22")
            self._send_gripper_command('close')
            return

        # 5) 'X 앤 Y' 패턴 엄격 매칭 — 두 숫자가 connector 로 이어져야 명령으로 인정
        proc_n, step_m, _has_move = parse_pose_command(text)
        if proc_n is None:
            # 일상 대화 / 잡담 / 무관 발화 → 조용히 무시 + 라벨 갱신
            self.parsed_text_sig.emit("⏭ 명령 패턴 없음", "#7F8C8D")
            self.status_sig.emit("⏭ 명령 패턴 없음 — 다음 발화 대기")
            return
        if not (1 <= proc_n <= 40) or step_m < 1:
            self.log_sig.emit(f"⚠ 범위 밖: prosess{proc_n} step{step_m}")
            self.parsed_text_sig.emit(
                f"⚠ 범위 밖: prosess{proc_n} step{step_m}", "#D68910")
            return

        # 5) 즉시 실행 (parsed_sig 가 이동용 라벨 표시)
        self.parsed_sig.emit(proc_n, step_m)
        self._execute_move(proc_n, step_m)

    # ── 로봇 이동 ────────────────────────────────────────────────────────
    def _execute_move(self, proc_n, step_m):
        """movel 을 백그라운드 스레드로 시작 — _processor_loop 가 계속 새 발화 처리.
        안 그러면 movel 블로킹 동안 '멈춰' 발화가 큐에 쌓여 늦게 처리됨."""
        # 이전 이동이 아직 진행 중이면 새 명령은 거절 (큐 적체 방지)
        if self._move_thread is not None and self._move_thread.is_alive():
            self.log_sig.emit(
                f"⏸ 이전 이동 진행 중 — 'prosess{proc_n}.step{step_m}' 명령 무시")
            return

        self._abort_flag.clear()

        def _do_move():
            self._is_moving = True
            try:
                db_idx = step_m - 1
                data = self.factory_ref.child(
                    f'prosess{proc_n}').child(str(db_idx)).get()
                if not isinstance(data, dict):
                    self.log_sig.emit(
                        f"❌ prosess{proc_n}/step{step_m} (DB idx={db_idx}) 데이터 없음")
                    return

                def _to_float(v, default=0.0):
                    try: return float(v)
                    except Exception: return default

                pose = [_to_float(data.get(c)) for c in ('x','y','z','a','b','c')]
                vel  = _to_float(data.get('vel'), 60.0)
                if vel <= 0: vel = 60.0

                if self._abort_flag.is_set():
                    self.log_sig.emit("⏹ abort — 이동 시작 취소")
                    return

                self.log_sig.emit(
                    f"▶ MOVEL prosess{proc_n}.step{step_m}  pose={pose}  vel={vel}")
                self.status_sig.emit(f"▶ 이동 중: prosess{proc_n}.step{step_m}")

                try:
                    from DSR_ROBOT2 import movel, posx, set_ref_coord, DR_BASE
                except Exception as e:
                    self.log_sig.emit(f"❌ DSR_ROBOT2 import 실패: {e}")
                    return
                try: set_ref_coord(DR_BASE)
                except Exception: pass
                # movel 자체는 블로킹 — abort 시 motion/move_stop 서비스가 끼어들어 종료
                movel(posx(pose), vel=vel, acc=vel)

                if self._abort_flag.is_set():
                    self.log_sig.emit(
                        f"⏹ abort — prosess{proc_n}.step{step_m} 이동 중 정지됨")
                    self.status_sig.emit("⏹ 이동 중단됨")
                else:
                    self.log_sig.emit(f"✅ 이동 완료 — prosess{proc_n}.step{step_m}")
                    self.status_sig.emit("✅ 완료 — 다음 발화 대기")
            except Exception as e:
                self.log_sig.emit(f"❌ 이동 실패: {e!r}")
            finally:
                self._is_moving = False

        self._move_thread = threading.Thread(target=_do_move, daemon=True)
        self._move_thread.start()

    # ── 정지 + 파싱 리셋 ────────────────────────────────────────────────
    def _abort_and_reset(self):
        """'멈춰/스톱' 발화 시 호출 — 진행 중 이동 중단 + 큐에 쌓인 발화 모두 폐기.

        1. abort_flag 설정 → 진행 중 movel 워커가 결과 보고할 때 'abort' 로 표시
        2. motion/move_stop ROS 서비스 호출 → 실제 로봇 모션 즉시 정지
        3. _utter_queue 비우기 → 정지 직전 큐에 쌓여있던 미처리 발화 무시
        4. status / log 로 명확히 안내"""
        # 1) abort 플래그
        self._abort_flag.set()

        # 2) 큐 리셋 — 정지 직전 누적된 다른 발화들 폐기
        cleared = 0
        try:
            while True:
                self._utter_queue.get_nowait()
                cleared += 1
        except queue.Empty:
            pass
        if cleared:
            self.log_sig.emit(f"🧹 발화 큐 리셋 — {cleared}개 미처리 발화 폐기")

        # 3) 실제 모션 정지 (백그라운드 ROS 서비스)
        self._send_stop_command()

        # 4) 안내
        self.status_sig.emit("🛑 정지 + 파싱 리셋 — 다음 '포즈' 발화 대기")

    # ── 그리퍼 (open / close) ────────────────────────────────────────────
    def _send_gripper_command(self, action):
        """gripper_modbus.gripper_open()/gripper_close() 백그라운드 호출.
        action: 'open' 또는 'close'."""
        if action not in ('open', 'close'):
            return

        def _run():
            try:
                # manage2/ 폴더가 sys.path 에 있어야 함 (Manage_view 가 init 시 추가).
                # standalone 실행 시도 import 가능하도록 안전망.
                if _THIS_DIR not in sys.path:
                    sys.path.insert(0, _THIS_DIR)
                import gripper_modbus as gm
                if action == 'open':
                    gm.gripper_open()
                    self.log_sig.emit("✅ 그리퍼 열림 완료")
                    self.status_sig.emit("✅ 그리퍼 OPEN — 다음 발화 대기")
                else:
                    gm.gripper_close()
                    self.log_sig.emit("✅ 그리퍼 닫힘 완료")
                    self.status_sig.emit("✅ 그리퍼 CLOSE — 다음 발화 대기")
            except Exception as e:
                self.log_sig.emit(f"❌ 그리퍼 {action} 실패: {e!r}")
                self.status_sig.emit(f"❌ 그리퍼 {action} 실패")
        threading.Thread(target=_run, daemon=True).start()

    # ── 정지 ─────────────────────────────────────────────────────────────
    def _send_stop_command(self):
        def _run():
            stop_node = None
            try:
                import rclpy
                from dsr_msgs2.srv import MoveStop
                if not rclpy.ok():
                    rclpy.init()
                stop_node = rclpy.create_node('jog_stt_stopper', namespace='dsr01')
                client = stop_node.create_client(MoveStop, 'motion/move_stop')
                if client.wait_for_service(timeout_sec=1.0):
                    req = MoveStop.Request()
                    req.stop_mode = 0
                    future = client.call_async(req)
                    rclpy.spin_until_future_complete(
                        stop_node, future, timeout_sec=2.0)
                    self.log_sig.emit("🛑 motion/move_stop 송신 완료 — 로봇 정지")
                    self.status_sig.emit("🛑 정지 — 다음 발화 대기")
                else:
                    self.log_sig.emit("⚠ motion/move_stop 서비스 없음 (로봇 미연결?)")
            except Exception as e:
                self.log_sig.emit(f"❌ 정지 명령 실패: {e!r}")
            finally:
                if stop_node is not None:
                    try: stop_node.destroy_node()
                    except Exception: pass
        threading.Thread(target=_run, daemon=True).start()

    # ── 슬롯 ─────────────────────────────────────────────────────────────
    @Slot(str, float)
    def _on_transcribed(self, text, sim):
        self.lbl_text.setText(f"💬  {text}    (화자 일치도 {sim:.3f})")
        self._log(f"💬 인식: '{text}'  (sim={sim:.3f})")

    @Slot(int, int)
    def _on_parsed(self, proc_n, step_m):
        self.lbl_parsed.setText(
            f"🎯 prosess{proc_n} · step{step_m} (DB idx={step_m - 1}) 으로 이동")
        # 이동 명령 시 라벨 색은 기본(초록) 그대로 유지
        self.lbl_parsed.setStyleSheet(
            "padding: 10px; background: #D5F5E3; font-size: 14px; font-weight: bold;"
            " border: 1px solid #27AE60; border-radius: 4px;")

    @Slot(str, str)
    def _on_parsed_text(self, text, color_hex):
        """모든 명령 (정지/그리퍼/무시 등) 즉시 lbl_parsed 갱신.

        text       — 표시할 라벨 텍스트
        color_hex  — 강조 색상 (테두리/배경 강조에 사용)
        """
        self.lbl_parsed.setText(text)
        # 색상에 따라 배경 살짝 옅게
        bg_map = {
            '#C0392B': '#FADBD8',   # 정지 — 빨강
            '#27AE60': '#D5F5E3',   # 그리퍼 OPEN — 초록
            '#E67E22': '#FAE5D3',   # 그리퍼 CLOSE — 주황
            '#7F8C8D': '#F2F3F4',   # 무시 — 회색
            '#D68910': '#FCF3CF',   # 경고 — 노랑
        }
        bg = bg_map.get(color_hex, '#FFFFFF')
        self.lbl_parsed.setStyleSheet(
            f"padding: 10px; background: {bg}; font-size: 14px; font-weight: bold;"
            f" border: 1px solid {color_hex}; border-radius: 4px;")

    @Slot(str)
    def _log(self, text):
        ts = datetime.now().strftime("%H:%M:%S")
        self.log.appendPlainText(f"[{ts}] {text}")

    @Slot(str)
    def _set_status(self, msg):
        self.status_lbl.setText(msg)


# ─── 진입점 ──────────────────────────────────────────────────────────────────
def main():
    app = QApplication(sys.argv)
    win = QMainWindow()
    win.setWindowTitle("🎤 STT 조그 V2 — 음성으로 공정 step 이동 + 화자 검증")
    win.resize(1100, 820)
    win.setCentralWidget(JogSTTUI())
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
