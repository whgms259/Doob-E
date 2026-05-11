#!/usr/bin/env python3
import json
import math
import os
import sys
import threading
import time
import wave
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from tempfile import NamedTemporaryFile


HOST = "0.0.0.0"
PORT = int(os.environ.get("ROBOT_WEB_PORT", "8000"))
COLOR_IMAGE_TOPIC = os.environ.get("ROBOT_COLOR_TOPIC", "/camera/camera/color/image_raw")
DEPTH_IMAGE_TOPIC = os.environ.get("ROBOT_DEPTH_TOPIC", "/camera/camera/aligned_depth_to_color/image_raw")
CAMERA_INFO_TOPIC = os.environ.get("ROBOT_CAMERA_INFO_TOPIC", "/camera/camera/color/camera_info")
STREAM_FPS = float(os.environ.get("ROBOT_STREAM_FPS", "15"))
JPEG_QUALITY = int(os.environ.get("ROBOT_JPEG_QUALITY", "70"))
# 0 = no resize (원본 해상도). 일반적으로 1280×720이라 800으로 줄이면 부하 60%↓
STREAM_MAX_WIDTH = int(os.environ.get("ROBOT_STREAM_MAX_WIDTH", "800"))
YOLO_ENABLED = os.environ.get("ROBOT_YOLO_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
# Yun이 검증한 모델 우선순위 — medium(53MB)이 nano(6MB)보다 정확도 높음.
# integration_node 베이스에서 best.pt 단독 lookup으로 회귀돼 nano를 우선 잡으며
# Gazebo target 위치가 살짝 어긋났던 회귀 fix. medium_best.pt가 있으면 그걸,
# 없으면 best.pt fallback (real-robot에서는 best.pt가 production 모델인 경우 대비).
_LOCAL_MODEL_CANDIDATES = ("medium_best.pt", "best.pt")
LOCAL_YOLO_MODEL_PATH = next(
    (os.path.join(os.path.dirname(__file__), name)
     for name in _LOCAL_MODEL_CANDIDATES
     if os.path.exists(os.path.join(os.path.dirname(__file__), name))),
    os.path.join(os.path.dirname(__file__), "best.pt"),
)
DEFAULT_YOLO_MODEL_PATH = LOCAL_YOLO_MODEL_PATH if os.path.exists(LOCAL_YOLO_MODEL_PATH) else os.path.expanduser("~/.config/Ultralytics/yoloe-26l-seg.pt")
YOLO_MODEL_PATH = os.environ.get("ROBOT_YOLO_MODEL", DEFAULT_YOLO_MODEL_PATH)
YOLO_FPS = float(os.environ.get("ROBOT_YOLO_FPS", "5"))
YOLO_SET_CLASSES = os.environ.get("ROBOT_YOLO_SET_CLASSES", "auto").lower()
# NMS tuning — ultralytics defaults (iou=0.7, no agnostic_nms) leave duplicate
# boxes on the same physical object when classes overlap (e.g. red bolt vs
# blue bolt on the same pixel cluster). Tighten iou and enable agnostic_nms
# to suppress cross-class overlaps. Configurable via env for real-robot tuning.
YOLO_IOU = float(os.environ.get("ROBOT_YOLO_IOU", "0.5"))
# YOLO confidence threshold — 0.25는 노이즈/빈 영역까지 객체로 잡아 false-positive 발생
# (사용자 보고: "너트 없는데도 빈 곳을 잡으려 함"). 0.5로 올려 stable detection만 통과.
YOLO_CONF = float(os.environ.get("ROBOT_YOLO_CONF", "0.5"))
YOLO_AGNOSTIC_NMS = os.environ.get("ROBOT_YOLO_AGNOSTIC_NMS", "1").lower() not in {"0", "false", "no", "off"}
# medium_best.pt도 best.pt와 동일한 sungyu_nut compound label schema를 사용.
DEFAULT_YOLO_LABEL_SCHEMA = "sungyu_nut" if os.path.basename(YOLO_MODEL_PATH) in {"best.pt", "medium_best.pt"} else "auto"
YOLO_LABEL_SCHEMA = os.environ.get("ROBOT_YOLO_LABEL_SCHEMA", DEFAULT_YOLO_LABEL_SCHEMA).lower()
VISION_COORDINATE_FRAME = os.environ.get("ROBOT_VISION_COORDINATE_FRAME", "camera_depth_optical_frame")
VISION_COORDINATE_UNIT = os.environ.get("ROBOT_VISION_COORDINATE_UNIT", "mm").lower()
EXTERNAL_VISION_COORDINATE_FRAME = os.environ.get("ROBOT_EXTERNAL_VISION_COORDINATE_FRAME", VISION_COORDINATE_FRAME)
EXTERNAL_VISION_COORDINATE_UNIT = os.environ.get("ROBOT_EXTERNAL_VISION_COORDINATE_UNIT", VISION_COORDINATE_UNIT).lower()
WAKE_WORD_ENABLED = os.environ.get("ROBOT_WAKE_WORD_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
WAKE_WORD_DEVICE = int(os.environ.get("ROBOT_WAKE_WORD_DEVICE", "10"))
WAKE_WORD_THRESHOLD = float(os.environ.get("ROBOT_WAKE_WORD_THRESHOLD", "0.5"))
WAKE_WORD_LABEL = os.environ.get("ROBOT_WAKE_WORD_LABEL", "두비야")
# Updated paths: integration commit bf86f7b8 removed Doob-E-yun / Doob-E-sungyu
# personal namespace folders. wakeup_word.py / command_parser.py / .env now
# live inside the new ROS2 packages (wake_word_node, stt_node). Each has an
# ROBOT_*_DIR env override for users who keep the old layout.
WAKE_WORD_DIR = os.environ.get(
    "ROBOT_WAKE_WORD_DIR",
    os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "wake_word_node", "wake_word_node")),
)
WAKE_WORD_MODEL = os.environ.get("ROBOT_WAKE_WORD_MODEL", os.path.join(WAKE_WORD_DIR, "models", "doobE.pkl"))
STT_ENABLED = os.environ.get("ROBOT_STT_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
STT_RECORD_SECONDS = float(os.environ.get("ROBOT_STT_RECORD_SECONDS", "5"))
STT_DEVICE = int(os.environ.get("ROBOT_STT_DEVICE", str(WAKE_WORD_DEVICE)))
STT_SAMPLE_RATE = int(os.environ.get("ROBOT_STT_SAMPLE_RATE", "16000"))
SUNGYU_STT_DIR = os.environ.get(
    "ROBOT_STT_DIR",
    os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "stt_node", "stt_node")),
)
STT_ENV_FILE = os.environ.get("ROBOT_STT_ENV_FILE", os.path.join(SUNGYU_STT_DIR, ".env"))
TTS_ENABLED = os.environ.get("ROBOT_TTS_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
TTS_MODEL = os.environ.get("ROBOT_TTS_MODEL", "gpt-4o-mini-tts")
TTS_VOICE = os.environ.get("ROBOT_TTS_VOICE", "onyx")
TTS_INSTRUCTIONS = os.environ.get(
    "ROBOT_TTS_INSTRUCTIONS",
    "한국어로 짧고 자연스럽게 말하세요. 정비소 도우미 로봇처럼 낮고 차분한 남성 톤을 유지하세요.",
)
TTS_MAX_CHARS = int(os.environ.get("ROBOT_TTS_MAX_CHARS", "160"))

# stt_node/.env를 server.py 시작 시점에 미리 로드 — KMA_API_KEY 같이 모듈 로드 타임에
# 읽는 env vars가 빈 값으로 굳지 않게 함. (이전엔 load_stt_tools() 첫 호출 시점에야
# .env가 들어와서 그 전에 읽힌 KMA_API_KEY가 ""이었음.)
try:
    from dotenv import load_dotenv as _early_load_dotenv
    if os.path.exists(STT_ENV_FILE):
        _early_load_dotenv(STT_ENV_FILE)
        print(f"[robot_web] early .env loaded: {STT_ENV_FILE}")
except ImportError:
    pass

# info action — 날씨/시간/인사/자기소개 응답용.
# 공공데이터포털 (data.go.kr) "단기예보 ((구) 동네예보) 조회서비스" — getVilageFcst endpoint.
# 발급: https://www.data.go.kr/data/15084084/openapi.do → 활용신청 (즉시 승인)
# 단기예보: 발표시각 02/05/08/11/14/17/20/23 (3시간), 매 발표는 3일치 예보.
KMA_API_KEY = os.environ.get("KMA_API_KEY", "")
WEATHER_DEFAULT_CITY = os.environ.get("ROBOT_WEATHER_DEFAULT_CITY", "서울")
KMA_API_URL = "https://apis.data.go.kr/1360000/VilageFcstInfoService_2.0/getVilageFcst"

# 주요 한국 도시 → 기상청 격자 좌표 (nx, ny).
# 출처: 기상청 격자좌표 변환표 (서비스 매뉴얼).
KMA_CITY_GRID = {
    "서울": (60, 127), "seoul": (60, 127),
    "부산": (98, 76),  "busan": (98, 76),
    "대구": (89, 90),  "daegu": (89, 90),
    "인천": (55, 124), "incheon": (55, 124),
    "광주": (58, 74),  "gwangju": (58, 74),
    "대전": (67, 100), "daejeon": (67, 100),
    "울산": (102, 84), "ulsan": (102, 84),
    "세종": (66, 103), "sejong": (66, 103),
    "수원": (60, 121), "suwon": (60, 121),
    "제주": (52, 38),  "jeju": (52, 38),
    "춘천": (73, 134), "chuncheon": (73, 134),
    "강릉": (92, 131), "gangneung": (92, 131),
    "전주": (63, 89),  "jeonju": (63, 89),
    "포항": (102, 94), "pohang": (102, 94),
    "창원": (90, 77),  "changwon": (90, 77),
}

# PTY (강수형태) 코드 → 한국어
KMA_PTY_LABELS = {
    "0": "강수 없음", "1": "비", "2": "비/눈", "3": "눈",
    "4": "소나기", "5": "빗방울", "6": "빗방울/눈날림", "7": "눈날림",
}

# SKY (하늘상태) 코드 → 한국어
KMA_SKY_LABELS = {"1": "맑음", "3": "구름많음", "4": "흐림"}

# 단기예보 발표시각 (3시간 간격, 발표 ~10분 후 조회 가능)
KMA_VILAGE_BASE_HOURS = [2, 5, 8, 11, 14, 17, 20, 23]
# Default: workspace-internal calibration (src/calibration/T_gripper2camera.npy).
# Override with ROBOT_GRIPPER_TO_CAMERA env when using a different calibration.
_DEFAULT_CALIB_PATH = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "calibration", "T_gripper2camera.npy")
)
GRIPPER_TO_CAMERA_PATH = os.environ.get("ROBOT_GRIPPER_TO_CAMERA", _DEFAULT_CALIB_PATH)
YOLO_CLASSES = ["red bolt", "blue bolt", "green bolt", "yellow bolt"]
YOLO_CLASS_COLORS = {
    "red bolt": (0, 0, 255),
    "blue bolt": (255, 100, 0),
    "green bolt": (0, 255, 0),
    "yellow bolt": (0, 255, 255),
}
COLOR_ALIASES = {
    "red": ["red", "빨간", "빨강", "빨간색", "붉은"],
    "blue": ["blue", "파란", "파랑", "파란색"],
    "green": ["green", "초록", "초록색", "녹색"],
    "yellow": ["yellow", "노란", "노랑", "노란색"],
}
SHAPE_ALIASES = {
    "triangle": ["triangle", "tri", "삼각", "삼각형"],
    "square": ["square", "rectangle", "rect", "사각", "사각형", "네모"],
    "hexagon": ["hexagon", "hex", "육각", "육각형"],
    "cross": ["cross", "십자", "십자형"],
}
CATEGORY_ALIASES = {
    "bolt": ["bolt", "볼트"],
    "nut": ["nut", "너트"],
    "tool": ["tool", "공구", "도구"],
}
SUNGYU_COLOR_CODES = {"R": "red", "B": "blue", "G": "green", "Y": "yellow"}
SUNGYU_SHAPE_CODES = {
    "T": "triangle", "R": "square", "H": "hexagon", "C": "cross",
    "Z": None,
}
SUNGYU_TYPE_CODES = {"N": "nut", "B": "bolt", "T": "tool"}
SUNGYU_TOOL_NAMES = {
    "HAMMER": "hammer",
    "BOX-END": "box_end",
    "BOXEND": "box_end",
    "BOX_END": "box_end",
    "PLIERS": "plier",
    "PLIER": "plier",
    "DRIVER": "driver",
    "MONKEY": "monkey",
}
DETECTION_COLOR_BGR = {
    "red": (0, 0, 255),
    "blue": (255, 100, 0),
    "green": (0, 255, 0),
    "yellow": (0, 255, 255),
}
PICK_KEYWORDS = ["pick", "grab", "잡", "집", "들어", "가져"]
SORT_KEYWORDS = ["sort", "arrange", "organize", "정리", "분류", "치워"]
VISION_HISTORY_SECONDS = float(os.environ.get("ROBOT_VISION_HISTORY_SECONDS", "2.5"))
VISION_HISTORY_MAX = int(os.environ.get("ROBOT_VISION_HISTORY_MAX", "40"))
VISION_STABLE_RATIO = float(os.environ.get("ROBOT_VISION_STABLE_RATIO", "0.5"))
VISION_STABLE_MIN_FRAMES = int(os.environ.get("ROBOT_VISION_STABLE_MIN_FRAMES", "2"))
SORT_SNAPSHOT_DIR = os.environ.get(
    "ROBOT_SORT_SNAPSHOT_DIR",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "snapshots"),
)
# Doosan dsr_bringup2가 namespace=ROBOT_ID로 joint_states publish하므로 default를 그에 맞춤.
_ROBOT_ID_FOR_HEARTBEAT = os.environ.get("ROBOT_ID", "dsr01")
ROBOT_HEARTBEAT_TOPIC = os.environ.get("ROBOT_HEARTBEAT_TOPIC", f"/{_ROBOT_ID_FOR_HEARTBEAT}/joint_states")
ROBOT_HEARTBEAT_TIMEOUT_SEC = float(os.environ.get("ROBOT_HEARTBEAT_TIMEOUT_SEC", "2.0"))
DEPTH_HEARTBEAT_TIMEOUT_SEC = float(os.environ.get("ROBOT_DEPTH_HEARTBEAT_TIMEOUT_SEC", "2.0"))
OBB_GRASP_ENABLE = {
    cat.strip().lower()
    for cat in os.environ.get("ROBOT_OBB_GRASP_ENABLE", "tool,bolt").split(",")
    if cat.strip()
}
OBB_FINGER_PERP = os.environ.get("ROBOT_OBB_FINGER_PERP", "1").lower() not in {"0", "false", "no", "off"}
OBB_YAW_OFFSET_DEG = float(os.environ.get("ROBOT_OBB_YAW_OFFSET_DEG", "0.0"))
OBB_MAX_DELTA_DEG = float(os.environ.get("ROBOT_OBB_MAX_DELTA_DEG", "90.0"))
OBB_TOOL_FLIP_180 = {
    name.strip().lower()
    for name in os.environ.get("ROBOT_OBB_TOOL_FLIP_180", "").split(",")
    if name.strip()
}

STATE_LOCK = threading.Lock()
FRAME_LOCK = threading.Lock()
VISION_HISTORY_LOCK = threading.Lock()
PENDING_SORT_LOCK = threading.Lock()
ACTIVE_COMMAND_ID = None
ACTIVE_COMMAND_CONSUMED = False
TARGET_CANDIDATE_PUBLISHER = None
SORT_TASK_PUBLISHER = None
SYSTEM_COMMAND_PUBLISHER = None
VISION_REFRESH_PUBLISHER = None
VISION_HISTORY = []
YOLO_PAUSED_FOR_SORT = False
PENDING_SORT = None  # {"command_id", "command", "kept_ids", "shortages"}
LAST_ROBOT_HEARTBEAT = 0.0
LAST_DEPTH_FRAME = 0.0
LAST_SIM_HEARTBEAT = 0.0  # /gz/joint_states 마지막 수신 시간 — SIM 감지용 (Gazebo가 7Hz로 publish)
# UI mic toggle — 로봇 동작 중 wake word 오작동 방지. /api/mic POST로 토글.
# True면 wake word 감지해도 무시. ROBOT_MIC_MUTED_ON_START=1로 startup 시 잠금 가능.
MIC_MUTED = os.environ.get("ROBOT_MIC_MUTED_ON_START", "0").lower() in {"1", "true", "yes", "on"}
# sort 완료 후 mic auto-unlock 지연 시간 — 모터 잔여 소음 / 사용자 짧은 발화로
# wake word 자동 재트리거되는 회귀 방지. idle 전환 후 N초 동안 mic 잠금 유지.
MIC_COOLDOWN_SEC = float(os.environ.get("ROBOT_MIC_COOLDOWN_SEC", "3.0"))
MIC_UNLOCK_TIMER: "threading.Timer | None" = None
MIC_TIMER_LOCK = threading.Lock()
FRAMES = {
    "color": None,
    "depth": None,
}
APP_STATE = {
    "vision": {
        "topic": "/vision/detected_objects",
        "timestamp": None,
        "total_count": 0,
        "objects": [],
    },
    "command": {
        "topic": "/system/command",
        "command_id": None,
        "raw_text": "",
        "action": None,
        "primary_criteria": None,
        "targets": [],
        "destinations": {},
    },
    "robot": {
        "topic": "/robot/status",
        "timestamp": None,
        "state": "idle",
        "current_target_id": None,
        "task_progress": {"current": 0, "total": 0},
        "message": "비전/명령 입력을 기다리는 중입니다.",
        "raw_text": "",
    },
    "voice": {
        "topic": "/voice/wake_word",
        "timestamp": None,
        "state": "idle",
        "event_id": 0,
        "wake_word": None,
        "confidence": None,
    },
}


def parse_detection_label(label):
    raw_label = str(label or "").strip()
    if not raw_label:
        return {"ignored": True, "class_name": raw_label}

    upper_label = raw_label.upper()

    stripped = upper_label
    if "_" in upper_label:
        head, tail = upper_label.split("_", 1)
        if head.isdigit():
            stripped = tail

    if stripped in {"HAND", "BACKGROUND"}:
        return {"ignored": True, "class_name": raw_label}

    if stripped in SUNGYU_TOOL_NAMES:
        tool_name = SUNGYU_TOOL_NAMES[stripped]
        return {
            "ignored": False,
            "class_name": raw_label,
            "category": "tool",
            "color": None,
            "shape": None,
            "name": tool_name,
            "label_schema": "sungyu_tool",
        }

    code_parts = stripped.split("_")
    if len(code_parts) == 3:
        color = SUNGYU_COLOR_CODES.get(code_parts[0])
        shape_key = code_parts[1]
        category = SUNGYU_TYPE_CODES.get(code_parts[2])
        shape_known = shape_key in SUNGYU_SHAPE_CODES
        shape = SUNGYU_SHAPE_CODES.get(shape_key) if shape_known else None
        if color and category and shape_known:
            display_parts = [v for v in [color, shape, category] if v]
            return {
                "ignored": False,
                "class_name": raw_label,
                "category": category,
                "color": color,
                "shape": shape,
                "name": " ".join(display_parts),
                "label_schema": "sungyu_compound",
            }
        if YOLO_LABEL_SCHEMA == "sungyu_nut":
            return {"ignored": True, "class_name": raw_label}

    text = raw_label.lower().replace("_", " ").replace("-", " ")
    color = None
    shape = None
    category = None
    for color_name, aliases in COLOR_ALIASES.items():
        if any(alias in text for alias in aliases):
            color = color_name
            break
    for shape_name, aliases in SHAPE_ALIASES.items():
        if any(alias in text for alias in aliases):
            shape = shape_name
            break
    for category_name, aliases in CATEGORY_ALIASES.items():
        if any(alias in text for alias in aliases):
            category = category_name
            break

    tokens = text.split()
    if not category and tokens:
        category = tokens[-1]

    return {
        "ignored": False,
        "class_name": raw_label,
        "category": category or "unknown",
        "color": color,
        "shape": shape,
        "name": raw_label,
        "label_schema": "text",
    }


def split_detection_label(label):
    parsed = parse_detection_label(label)
    return parsed.get("color"), parsed.get("category")


def make_detection_id(color, category, index, shape=None, name=None):
    if category == "tool" and name:
        prefix = f"tool_{str(name).lower().replace(' ', '_')}"
    else:
        parts = [value for value in [color, shape, category] if value]
        prefix = "_".join(parts) if parts else "object"
    return f"{prefix}_{index:03d}"


def should_set_yolo_classes():
    if YOLO_SET_CLASSES in {"1", "true", "yes", "on"}:
        return True
    if YOLO_SET_CLASSES in {"0", "false", "no", "off"}:
        return False
    return "yoloe" in os.path.basename(YOLO_MODEL_PATH).lower()


def command_text(command):
    pieces = [
        command.get("raw_text", ""),
        command.get("transcript", ""),
        command.get("action", ""),
        command.get("primary_criteria", ""),
    ]
    for key in ("target", "object", "label", "name", "category", "color", "shape"):
        if command.get(key):
            pieces.append(str(command.get(key)).replace("_", " "))
    for target in command.get("targets") or []:
        pieces.append(str(target).replace("_", " "))
    for exclude in command.get("exclude") or []:
        pieces.append(str(exclude).replace("_", " "))
    return " ".join(str(piece) for piece in pieces if piece).lower()


def infer_requested_colors(command):
    text = command_text(command)
    explicit = command.get("color")
    colors = {explicit} if explicit else set()
    for color, aliases in COLOR_ALIASES.items():
        if any(alias in text for alias in aliases):
            colors.add(color)
    return {color for color in colors if color}


def infer_requested_categories(command):
    text = command_text(command)
    categories = set()
    explicit = command.get("category")
    if explicit:
        categories.add(str(explicit).lower())
    for target in command.get("targets") or []:
        target_text = str(target).lower().replace("_", " ")
        for category, aliases in CATEGORY_ALIASES.items():
            if category == target_text or any(alias in target_text for alias in aliases):
                categories.add(category)
    for category, aliases in CATEGORY_ALIASES.items():
        if any(alias in text for alias in aliases):
            categories.add(category)
    if "part" in text or "부품" in text:
        categories.update(["bolt", "nut"])
    return categories


def infer_requested_shapes(command):
    text = command_text(command)
    explicit = command.get("shape")
    shapes = {str(explicit).lower()} if explicit else set()
    for shape, aliases in SHAPE_ALIASES.items():
        if any(alias in text for alias in aliases):
            shapes.add(shape)
    return {shape for shape in shapes if shape}


def is_pick_command(command):
    text = command_text(command)
    return command.get("action") in {"pick", "grab"} or any(keyword in text for keyword in PICK_KEYWORDS)


def is_sort_command(command):
    text = command_text(command)
    return command.get("action") == "sort" or any(keyword in text for keyword in SORT_KEYWORDS)


def parse_object_selector(entry):
    if not entry:
        return {}
    text = str(entry).lower().strip().replace("-", "_").replace(" ", "_")
    if text.startswith("tool_") and len(text) > 5:
        return {"category": "tool", "name": text[5:]}

    selector = {}
    for token in text.split("_"):
        for color, aliases in COLOR_ALIASES.items():
            if token == color or token in aliases:
                selector["color"] = color
        for shape, aliases in SHAPE_ALIASES.items():
            if token == shape or token in aliases:
                selector["shape"] = shape
        for category, aliases in CATEGORY_ALIASES.items():
            if token == category or token in aliases:
                selector["category"] = category
    return selector


def object_matches_selector(obj, selector):
    if not selector:
        return False
    if selector.get("name") and str(obj.get("name") or "").lower() != selector["name"]:
        return False
    for key in ("color", "shape", "category"):
        if not selector.get(key):
            continue
        obj_value = obj.get(key)
        if key == "shape" and obj_value is None:
            continue
        if obj_value != selector[key]:
            return False
    return True


def object_is_excluded(obj, exclude_list):
    return any(object_matches_selector(obj, parse_object_selector(entry)) for entry in (exclude_list or []))


def score_target_object(obj, requested_colors, requested_categories, requested_shapes):
    category = obj.get("category")
    color = obj.get("color")
    shape = obj.get("shape")
    name = str(obj.get("name") or "").lower()

    if requested_categories and category not in requested_categories:
        return None
    if requested_colors and color not in requested_colors and not any(color_name in name for color_name in requested_colors):
        return None
    if requested_shapes and shape is not None and shape not in requested_shapes and not any(shape_name in name for shape_name in requested_shapes):
        return None

    score = 0.0
    if category in requested_categories:
        score += 10.0
    if color in requested_colors or any(color_name in name for color_name in requested_colors):
        score += 5.0
    if shape in requested_shapes or any(shape_name in name for shape_name in requested_shapes):
        score += 3.0
    try:
        score += float(obj.get("confidence") or 0.0)
    except (TypeError, ValueError):
        pass
    return score


def select_command_target(command, vision):
    objects = vision.get("objects") or []
    if not objects:
        return None

    requested_colors = infer_requested_colors(command)
    requested_categories = infer_requested_categories(command)
    requested_shapes = infer_requested_shapes(command)
    if not requested_colors and not requested_categories and not requested_shapes:
        return None

    candidates = []
    for obj in objects:
        if object_is_excluded(obj, command.get("exclude")):
            continue
        score = score_target_object(obj, requested_colors, requested_categories, requested_shapes)
        if score is not None:
            candidates.append((score, obj))

    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0], reverse=True)
    return candidates[0][1]


def target_message(command, target):
    label = target.get("name") or " ".join(
        value for value in [target.get("color"), target.get("shape"), target.get("category")] if value
    )
    action = "집기 대상" if is_pick_command(command) else "작업 대상"
    confidence = target.get("confidence")
    confidence_text = f" (conf {float(confidence):.2f})" if isinstance(confidence, (int, float)) else ""
    return f"{label}을(를) {action}으로 선택했습니다.{confidence_text}"


def get_robot_pose_matrix(x, y, z, rx, ry, rz):
    import numpy as np
    from scipy.spatial.transform import Rotation

    rotation = Rotation.from_euler("ZYZ", [rx, ry, rz], degrees=True).as_matrix()
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = [x, y, z]
    return transform


def get_current_robot_pose_optional():
    try:
        from DSR_ROBOT2 import get_current_posx
        return list(get_current_posx()[0])
    except Exception as exc:
        return None, str(exc)


def coordinate_unit_scale(unit):
    normalized = str(unit or "mm").lower()
    if normalized in {"m", "meter", "meters"}:
        return 1000.0
    if normalized in {"cm", "centimeter", "centimeters"}:
        return 10.0
    return 1.0


def coordinates_to_mm(coords, unit):
    scale = coordinate_unit_scale(unit)
    return {
        "x": float(coords["x"]) * scale,
        "y": float(coords["y"]) * scale,
        "z": float(coords["z"]) * scale,
    }


def normalize_grasp_yaw_deg(angle_deg, category, name=None):
    """OBB 이미지 각도 → 그리퍼 손목 yaw 오프셋(도). 적용 대상이 아니면 None."""
    if angle_deg is None:
        return None
    if category not in OBB_GRASP_ENABLE:
        return None
    yaw = float(angle_deg)
    if OBB_FINGER_PERP:
        yaw += 90.0
    yaw += OBB_YAW_OFFSET_DEG
    yaw = ((yaw + 90.0) % 180.0) - 90.0
    if yaw > OBB_MAX_DELTA_DEG:
        yaw = OBB_MAX_DELTA_DEG
    elif yaw < -OBB_MAX_DELTA_DEG:
        yaw = -OBB_MAX_DELTA_DEG
    if name and str(name).lower() in OBB_TOOL_FLIP_180:
        yaw += 180.0
    return round(yaw, 2)


def is_robot_base_frame(frame):
    normalized = str(frame or "").lower()
    return normalized in {"robot_base", "base", "dsr_base", "base_link", "robot"} or normalized.endswith("/base_link")


def transform_camera_to_base(camera_coords, robot_pose, gripper_to_camera_path, coordinate_unit="mm"):
    import numpy as np

    gripper_to_camera = np.load(gripper_to_camera_path)
    coords_mm = coordinates_to_mm(camera_coords, coordinate_unit)
    camera_coord_mm = np.array([
        coords_mm["x"],
        coords_mm["y"],
        coords_mm["z"],
        1.0,
    ])

    base_to_gripper = get_robot_pose_matrix(*robot_pose)
    base_to_camera = base_to_gripper @ gripper_to_camera
    base_coord_mm = base_to_camera @ camera_coord_mm
    return {
        "x": round(float(base_coord_mm[0]), 3),
        "y": round(float(base_coord_mm[1]), 3),
        "z": round(float(base_coord_mm[2]), 3),
    }


def make_target_pose_preview(target):
    coords = target.get("coordinates")
    coordinate_unit = str(target.get("coordinate_unit") or target.get("camera_unit") or VISION_COORDINATE_UNIT).lower()
    coordinate_frame = target.get("coordinate_frame") or target.get("frame_id") or VISION_COORDINATE_FRAME
    source = "robot_base" if is_robot_base_frame(coordinate_frame) else "camera"
    preview = {
        "source": source,
        "object_id": target.get("id"),
        "coordinate_frame": coordinate_frame,
        "coordinate_unit": coordinate_unit,
        "camera_coordinates": coords if source == "camera" else None,
        "pixel": target.get("pixel"),
        "depth_mm": target.get("depth_mm"),
        "bbox": target.get("bbox"),
        "camera_unit": coordinate_unit if source == "camera" else None,
        "robot_base_coordinates": None,
        "robot_base_unit": "mm",
        "robot_pose": None,
        "calibration_path": GRIPPER_TO_CAMERA_PATH,
    }

    if not coords:
        return preview
    if source == "robot_base":
        preview["robot_base_coordinates"] = coordinates_to_mm(coords, coordinate_unit)
        return preview

    if not os.path.exists(GRIPPER_TO_CAMERA_PATH):
        preview["robot_base_error"] = "calibration_file_missing"
        return preview

    robot_pose_result = get_current_robot_pose_optional()
    if isinstance(robot_pose_result, tuple):
        robot_pose, error = robot_pose_result
    else:
        robot_pose, error = robot_pose_result, None
    if not robot_pose:
        preview["robot_base_error"] = error or "robot_pose_unavailable"
        return preview

    try:
        preview["robot_pose"] = robot_pose
        preview["robot_base_coordinates"] = transform_camera_to_base(
            coords,
            robot_pose,
            GRIPPER_TO_CAMERA_PATH,
            coordinate_unit,
        )
    except Exception as exc:
        preview["robot_base_error"] = str(exc)

    return preview


def make_target_candidate(command, target, preview):
    return {
        "topic": "/robot/target_candidate",
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "command_id": command.get("command_id"),
        "raw_text": command.get("raw_text"),
        "object_id": target.get("id"),
        "category": target.get("category"),
        "name": target.get("name"),
        "color": target.get("color"),
        "shape": target.get("shape"),
        "confidence": target.get("confidence"),
        "coordinate_frame": preview.get("coordinate_frame"),
        "coordinate_unit": preview.get("coordinate_unit"),
        "camera_coordinates": preview.get("camera_coordinates"),
        "camera_unit": preview.get("camera_unit"),
        "robot_base_coordinates": preview.get("robot_base_coordinates"),
        "robot_base_unit": preview.get("robot_base_unit"),
        "pixel": preview.get("pixel"),
        "depth_mm": preview.get("depth_mm"),
        "bbox": preview.get("bbox"),
    }


def publish_target_candidate(candidate):
    publisher = TARGET_CANDIDATE_PUBLISHER
    if publisher is None:
        print("[robot_web] /robot/target_candidate publisher is not ready.")
        return
    try:
        from std_msgs.msg import String
        msg = String()
        msg.data = json.dumps(candidate, ensure_ascii=False)
        publisher.publish(msg)
        print(f"[robot_web] Published target candidate: {candidate.get('object_id')}")
    except Exception as exc:
        print(f"[robot_web] Failed to publish target candidate: {exc}")


def publish_system_command(payload):
    """Forward a locally-parsed /system/command (e.g. STOP) to robot nodes.

    Without this, action="stop" parsed from local STT only updated APP_STATE +
    cleared pending_sort, but never reached robot_action_node / robot_sort_node
    so an in-progress motion or batch ignored the user's "정지" / "스톱".

    Returns True if published successfully, False otherwise (e.g. publisher
    not yet wired up). Callers like /api/stop surface this in the JSON
    response so the UI can decide whether to retry.
    """
    publisher = SYSTEM_COMMAND_PUBLISHER
    if publisher is None:
        print("[robot_web] /system/command publisher is not ready.")
        return False
    try:
        from std_msgs.msg import String
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        publisher.publish(msg)
        print(f"[robot_web] Published /system/command: action={payload.get('action')}")
        return True
    except Exception as exc:
        print(f"[robot_web] Failed to publish /system/command: {exc}")
        return False


def remember_vision_snapshot(vision):
    snapshot = json.loads(json.dumps(vision or {}, ensure_ascii=False))
    now = time.time()
    with VISION_HISTORY_LOCK:
        VISION_HISTORY.append((now, snapshot))
        cutoff = now - VISION_HISTORY_SECONDS
        while VISION_HISTORY and (VISION_HISTORY[0][0] < cutoff or len(VISION_HISTORY) > VISION_HISTORY_MAX):
            VISION_HISTORY.pop(0)


def read_recent_vision_snapshots():
    now = time.time()
    cutoff = now - VISION_HISTORY_SECONDS
    with VISION_HISTORY_LOCK:
        return [
            json.loads(json.dumps(snapshot, ensure_ascii=False))
            for ts, snapshot in VISION_HISTORY
            if ts >= cutoff
        ]


def stable_object_key(obj):
    bbox = obj.get("bbox") or {}
    pixel = obj.get("pixel") or {}
    cx = bbox.get("cx", pixel.get("x"))
    cy = bbox.get("cy", pixel.get("y"))
    bucket_x = int(float(cx) // 80) if cx is not None else 0
    bucket_y = int(float(cy) // 80) if cy is not None else 0
    return (
        obj.get("category"),
        obj.get("color"),
        obj.get("shape"),
        obj.get("name") or obj.get("class_name"),
        bucket_x,
        bucket_y,
    )


def object_confidence(obj):
    try:
        return float(obj.get("confidence") or 0.0)
    except (TypeError, ValueError):
        return 0.0


def _median(values):
    cleaned = []
    for v in values:
        if v is None:
            continue
        try:
            cleaned.append(float(v))
        except (TypeError, ValueError):
            continue
    if not cleaned:
        return None
    cleaned.sort()
    n = len(cleaned)
    mid = n // 2
    return cleaned[mid] if n % 2 else 0.5 * (cleaned[mid - 1] + cleaned[mid])


def _apply_median_position(obj, frames):
    bbox = obj.get("bbox")
    if isinstance(bbox, dict):
        for field in ("cx", "cy"):
            m = _median([(f.get("bbox") or {}).get(field) for f in frames])
            if m is not None:
                bbox[field] = m
    pixel = obj.get("pixel")
    if isinstance(pixel, dict):
        for field in ("x", "y"):
            m = _median([(f.get("pixel") or {}).get(field) for f in frames])
            if m is not None:
                pixel[field] = m
    m = _median([f.get("depth_mm") for f in frames])
    if m is not None:
        obj["depth_mm"] = m
    coords = obj.get("coordinates")
    if isinstance(coords, (list, tuple)) and coords:
        median_coords = list(coords)
        for i in range(len(coords)):
            vals = []
            for f in frames:
                fc = f.get("coordinates")
                if isinstance(fc, (list, tuple)) and len(fc) > i:
                    vals.append(fc[i])
            m = _median(vals)
            if m is not None:
                median_coords[i] = m
        obj["coordinates"] = median_coords


def make_stable_sort_vision(command, vision):
    snapshots = read_recent_vision_snapshots()
    if not snapshots:
        snapshots = [vision]

    total_frames = len(snapshots)
    raw_targets = command.get("targets") or []
    target_selectors = [parse_object_selector(t) for t in raw_targets]
    target_selectors = [s for s in target_selectors if s]
    merged = {}
    for snapshot in snapshots:
        for obj in (snapshot.get("objects") or []):
            if target_selectors and not any(object_matches_selector(obj, sel) for sel in target_selectors):
                continue
            if object_is_excluded(obj, command.get("exclude")):
                continue
            key = stable_object_key(obj)
            current = merged.get(key)
            if current is None:
                merged[key] = {
                    "best": obj,
                    "best_confidence": object_confidence(obj),
                    "frames": [obj],
                }
                continue
            current["frames"].append(obj)
            confidence = object_confidence(obj)
            if confidence >= current["best_confidence"]:
                current["best"] = obj
                current["best_confidence"] = confidence

    if total_frames >= VISION_STABLE_MIN_FRAMES:
        min_required = max(VISION_STABLE_MIN_FRAMES, int(round(total_frames * VISION_STABLE_RATIO)))
    else:
        min_required = 1

    objects = []
    dropped = 0
    for item in merged.values():
        seen = len(item["frames"])
        if seen < min_required:
            dropped += 1
            continue
        obj = json.loads(json.dumps(item["best"], ensure_ascii=False))
        _apply_median_position(obj, item["frames"])
        obj["stable_seen_count"] = seen
        obj["stable_total_frames"] = total_frames
        objects.append(obj)

    objects.sort(key=lambda obj: (
        str(obj.get("category") or ""),
        str(obj.get("color") or ""),
        str(obj.get("shape") or ""),
        str(obj.get("id") or ""),
    ))

    return {
        **vision,
        "objects": objects,
        "total_count": len(objects),
        "snapshot": {
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "source": "recent_vision_history",
            "history_seconds": VISION_HISTORY_SECONDS,
            "history_frames": total_frames,
            "object_count": len(objects),
            "min_required_frames": min_required,
            "stable_ratio": VISION_STABLE_RATIO,
            "dropped_unstable": dropped,
            "frozen": True,
        },
    }


def apply_keep_selection(stable_vision, command, locked_kept_ids=None):
    """keep 룰 적용. ID 잠금 우선, 그 다음 신뢰도 desc."""
    keep_rules = command.get("keep") or []
    objects = stable_vision.get("objects") or []

    if not keep_rules:
        return {
            "kept_objects": [],
            "sortable_objects": list(objects),
            "shortages": [],
            "kept_ids": [],
        }

    locked = set(locked_kept_ids or [])
    kept_ids = set()
    kept_objects = []
    shortages = []

    for rule in keep_rules:
        if not isinstance(rule, dict):
            continue
        selector_text = rule.get("selector")
        try:
            count = int(rule.get("count", 0))
        except (TypeError, ValueError):
            count = 0
        if not selector_text or count <= 0:
            continue
        sel = parse_object_selector(selector_text)
        if not sel:
            continue
        matches = [o for o in objects if object_matches_selector(o, sel)]
        locked_matches = [o for o in matches if o.get("id") in locked]
        unlocked = [o for o in matches if o.get("id") not in locked]
        unlocked.sort(key=lambda o: object_confidence(o), reverse=True)
        ordered = locked_matches + unlocked
        chosen = ordered[:count]
        for obj in chosen:
            kept_ids.add(obj.get("id"))
            kept_objects.append(obj)
        if len(matches) < count:
            shortages.append({
                "selector": selector_text,
                "required": count,
                "matched": len(matches),
                "deficit": count - len(matches),
            })

    sortable = [o for o in objects if o.get("id") not in kept_ids]
    return {
        "kept_objects": kept_objects,
        "sortable_objects": sortable,
        "shortages": shortages,
        "kept_ids": list(kept_ids),
    }


def summarize_object_categories(objects):
    summary = {"bolt": 0, "nut": 0, "tool": 0, "total": 0}
    for obj in objects or []:
        category = obj.get("category") or "unknown"
        if category not in summary:
            summary[category] = 0
        summary[category] += 1
        summary["total"] += 1
    return summary


def make_sort_task(command, vision):
    objects = []
    for obj in (vision.get("objects") or []):
        if object_is_excluded(obj, command.get("exclude")):
            continue
        preview = make_target_pose_preview(obj)
        objects.append({
            **obj,
            "target_pose_preview": preview,
            "robot_base_coordinates": preview.get("robot_base_coordinates"),
            "robot_base_unit": preview.get("robot_base_unit"),
            "camera_coordinates": preview.get("camera_coordinates"),
            "camera_unit": preview.get("camera_unit"),
            "coordinate_frame": preview.get("coordinate_frame"),
            "coordinate_unit": preview.get("coordinate_unit"),
            "robot_base_error": preview.get("robot_base_error"),
        })
    return {
        "topic": "/robot/sort_task",
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "snapshot": vision.get("snapshot"),
        "command": command,
        "vision": {
            **vision,
            "objects": objects,
            "total_count": len(objects),
        },
    }


def publish_sort_task(task):
    publisher = SORT_TASK_PUBLISHER
    if publisher is None:
        print("[robot_web] /robot/sort_task publisher is not ready.")
        return
    try:
        from std_msgs.msg import String
        msg = String()
        msg.data = json.dumps(task, ensure_ascii=False)
        publisher.publish(msg)
        command_id = (task.get("command") or {}).get("command_id")
        count = len(((task.get("vision") or {}).get("objects") or []))
        snapshot = task.get("snapshot") or {}
        frames = snapshot.get("history_frames", "-")
        seconds = snapshot.get("history_seconds", "-")
        # 진단: 자동 재실행 의심 시 publish 호출자 추적용. 정상 흐름은 refresh_robot_target
        # (사용자 명령 직후) 또는 process_pending_sort_if_ready (shortage 해소 후).
        import sys as _sys
        caller = _sys._getframe(1).f_code.co_name if hasattr(_sys, "_getframe") else "?"
        print(f"[robot_web] Published sort task: {command_id} objects={count} history_frames={frames} history_seconds={seconds} caller={caller}")
    except Exception as exc:
        print(f"[robot_web] Failed to publish sort task: {exc}")


def is_sort_work_state(state):
    return state in {
        "sort_requested",
        "sorting",
        "sort_item_ready",
        "moving",
        "picking",
        "placing",
        "sort_item_done",
    }


def _delayed_mic_unlock():
    """MIC_COOLDOWN_SEC 경과 후 mic unlock — 모터 잔여 소음/사용자 발화로
    wake word 재트리거 막기 위한 지연. 도중에 새 모션 시작되면 sync_yolo_pause_from_robot
    에서 timer cancel해 unlock 보류."""
    global MIC_MUTED, MIC_UNLOCK_TIMER
    with MIC_TIMER_LOCK:
        MIC_UNLOCK_TIMER = None
        MIC_MUTED = False
    print(f"[robot_web] Mic unlocked after {MIC_COOLDOWN_SEC:.1f}s cooldown")


def sync_yolo_pause_from_robot(robot):
    global YOLO_PAUSED_FOR_SORT, MIC_MUTED, MIC_UNLOCK_TIMER
    state = (robot or {}).get("state")
    phase = (robot or {}).get("phase")
    # 사용자 요청: 로봇이 홈 위치(idle) 정지 시에만 bbox 표시.
    # 로봇이 움직이면 카메라가 딸려 움직여 bbox가 노이지함.
    # state=None(초기/미응답)은 unpause로 두어 첫 vision 표시 가능.
    # 5-enum (INTERFACES.md §3): {idle, moving, picking, placing, error}.
    # phase="observing": refresh_remaining_plan이 ORIGIN_POS 복귀 후 잔여 좌표 재감지 중 —
    # 카메라 pose가 idle과 동일하므로 unpause해 fresh bbox 표시.
    is_observing = state == "moving" and phase == "observing"
    should_pause = state is not None and state != "idle" and not is_observing
    # Mic 자동 잠금 — 모터 소음으로 wake word 오감지 → 같은 명령 자동 재실행 방지.
    # 잠금은 즉시. 해제는 cooldown 후 (sort 완료 직후 잔여 소음 윈도우 차단).
    with MIC_TIMER_LOCK:
        if should_pause:
            # 모션 시작 / 진행 중 — 즉시 잠금 + 보류된 unlock 취소
            if MIC_UNLOCK_TIMER is not None:
                MIC_UNLOCK_TIMER.cancel()
                MIC_UNLOCK_TIMER = None
            if not MIC_MUTED:
                MIC_MUTED = True
                print(f"[robot_web] Mic auto-locked (robot state={state}, phase={phase})")
        else:
            # idle 전환 — cooldown 후 unlock (이미 unlocked거나 timer 진행 중이면 no-op)
            if MIC_MUTED and MIC_UNLOCK_TIMER is None:
                MIC_UNLOCK_TIMER = threading.Timer(MIC_COOLDOWN_SEC, _delayed_mic_unlock)
                MIC_UNLOCK_TIMER.daemon = True
                MIC_UNLOCK_TIMER.start()
                print(f"[robot_web] Mic unlock scheduled in {MIC_COOLDOWN_SEC:.1f}s (state={state}, phase={phase})")
    if should_pause != YOLO_PAUSED_FOR_SORT:
        YOLO_PAUSED_FOR_SORT = should_pause
        print(f"[robot_web] YOLO {'paused (robot moving: ' + str(state) + ')' if should_pause else 'resumed (robot idle)'}")


def clear_pending_sort():
    global PENDING_SORT
    with PENDING_SORT_LOCK:
        PENDING_SORT = None


def format_shortage_message(shortages):
    if not shortages:
        return ""
    parts = []
    for s in shortages:
        sel = s.get("selector", "?")
        deficit = s.get("deficit", 0)
        parts.append(f"{sel} {deficit}개 부족")
    return " · ".join(parts) + " — 추가 후 자동 시작"


def process_pending_sort_if_ready():
    """vision 업데이트마다 호출. PENDING_SORT가 있으면 재평가하고, 부족 해소 시 task 발행."""
    global PENDING_SORT
    with PENDING_SORT_LOCK:
        pending = PENDING_SORT
    if not pending:
        return

    state = read_state()
    vision = state.get("vision") or {}
    command = pending["command"]
    stable_vision = make_stable_sort_vision(command, vision)
    keep_result = apply_keep_selection(stable_vision, command, locked_kept_ids=pending.get("kept_ids"))
    snap_meta = stable_vision.setdefault("snapshot", {})
    snap_meta["kept_ids"] = keep_result["kept_ids"]
    snap_meta["shortages"] = keep_result["shortages"]

    robot = dict(state.get("robot") or {})
    robot.update({
        "topic": "/robot/status",
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "raw_text": command.get("raw_text", robot.get("raw_text", "")),
    })

    if keep_result["shortages"]:
        with PENDING_SORT_LOCK:
            PENDING_SORT = {**pending, "kept_ids": keep_result["kept_ids"]}
        robot.update({
            "state": "sort_pending_items",
            "message": format_shortage_message(keep_result["shortages"]),
            "target_pose_preview": {
                "snapshot": stable_vision.get("snapshot"),
                "object_count": len(keep_result["sortable_objects"]),
                "kept_count": len(keep_result["kept_objects"]),
                "shortages": keep_result["shortages"],
                "remaining_summary": summarize_object_categories(keep_result["sortable_objects"]),
                "frozen": False,
            },
            "task_progress": {"current": 0, "total": len(keep_result["sortable_objects"])},
        })
        update_state("robot", robot)
        return

    with PENDING_SORT_LOCK:
        PENDING_SORT = None

    sortable_vision = {**stable_vision, "objects": keep_result["sortable_objects"], "total_count": len(keep_result["sortable_objects"])}
    snapshot_image_path = save_sort_snapshot_image(command.get("command_id"), sortable_vision)
    if snapshot_image_path:
        snap_meta["image_path"] = snapshot_image_path
    task = make_sort_task(command, sortable_vision)
    sync_yolo_pause_from_robot({"state": "sort_requested"})
    kept_msg = f", {len(keep_result['kept_objects'])}개 보존" if keep_result["kept_objects"] else ""
    robot.update({
        "state": "sort_requested",
        "message": f"부족 해소. 정리 대상 {len(keep_result['sortable_objects'])}개{kept_msg}",
        "target_pose_preview": {
            "snapshot": sortable_vision.get("snapshot"),
            "object_count": len(keep_result["sortable_objects"]),
            "kept_count": len(keep_result["kept_objects"]),
            "shortages": [],
            "remaining_summary": summarize_object_categories(keep_result["sortable_objects"]),
            "frozen": True,
        },
        "task_progress": {"current": 0, "total": len(keep_result["sortable_objects"])},
    })
    update_state("robot", robot)
    publish_sort_task(task)


def refresh_robot_target():
    global ACTIVE_COMMAND_CONSUMED, PENDING_SORT
    if not ACTIVE_COMMAND_ID or ACTIVE_COMMAND_CONSUMED:
        return

    state = read_state()
    command = state.get("command") or {}
    if command.get("command_id") != ACTIVE_COMMAND_ID:
        return

    vision = state.get("vision") or {}
    target = select_command_target(command, vision)
    robot = state.get("robot") or {}
    robot = dict(robot)
    robot.update({
        "topic": "/robot/status",
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "raw_text": command.get("raw_text", robot.get("raw_text", "")),
    })

    # Info: 정보 질의 (날씨/시간/인사/자기소개). robot 무동작, 응답 텍스트를 robot.message에
    # 담고 phase="info_response"로 표시 → 브라우저 maybeSpeakState가 TTS 자동 재생.
    if command.get("action") == "info":
        try:
            answer = handle_info_command(command)
        except Exception as exc:
            print(f"[robot_web] info handler failed: {exc}")
            answer = "정보를 가져오는 중 문제가 발생했어요."
        print(f"[robot_web] info reply: type={command.get('info_type')} answer={answer!r}")
        robot.update({
            "state": "idle",
            "phase": "info_response",
            "message": answer,
            "current_target_id": None,
            "target": None,
        })
        ACTIVE_COMMAND_CONSUMED = True
        update_state("robot", robot)
        return

    # Reject: 처리 불가 명령 (out_of_scope / noise / ambiguous).
    # robot 무동작, UI에 안내 메시지만 표시.
    if command.get("action") == "reject":
        reason_label = {
            "out_of_scope": "처리할 수 없는 명령입니다",
            "ambiguous": "명령이 모호합니다",
            "noise": "잘못 들었습니다",
        }.get(command.get("reason"), "처리할 수 없는 명령입니다")
        raw = command.get("raw_text", "")
        robot.update({
            "message": f"{reason_label}. (입력: \"{raw}\")",
            "current_target_id": None,
            "target": None,
        })
        ACTIVE_COMMAND_CONSUMED = True
        update_state("robot", robot)
        return

    if is_sort_command(command) and not is_pick_command(command):
        stable_vision = make_stable_sort_vision(command, vision)
        keep_result = apply_keep_selection(stable_vision, command, locked_kept_ids=None)
        snap_meta = stable_vision.setdefault("snapshot", {})
        snap_meta["kept_ids"] = keep_result["kept_ids"]
        snap_meta["shortages"] = keep_result["shortages"]

        if keep_result["shortages"]:
            with PENDING_SORT_LOCK:
                PENDING_SORT = {
                    "command_id": command.get("command_id"),
                    "command": command,
                    "kept_ids": keep_result["kept_ids"],
                }
            ACTIVE_COMMAND_CONSUMED = True
            robot.update({
                "state": "sort_pending_items",
                "current_target_id": None,
                "message": format_shortage_message(keep_result["shortages"]),
                "target": None,
                "target_pose_preview": {
                    "snapshot": stable_vision.get("snapshot"),
                    "object_count": len(keep_result["sortable_objects"]),
                    "kept_count": len(keep_result["kept_objects"]),
                    "shortages": keep_result["shortages"],
                    "remaining_summary": summarize_object_categories(keep_result["sortable_objects"]),
                    "frozen": False,
                },
                "task_progress": {"current": 0, "total": len(keep_result["sortable_objects"])},
            })
        else:
            sortable_vision = {**stable_vision, "objects": keep_result["sortable_objects"], "total_count": len(keep_result["sortable_objects"])}
            snapshot_image_path = save_sort_snapshot_image(command.get("command_id"), sortable_vision)
            if snapshot_image_path:
                snap_meta["image_path"] = snapshot_image_path
            task = make_sort_task(command, sortable_vision)
            ACTIVE_COMMAND_CONSUMED = True
            sync_yolo_pause_from_robot({"state": "sort_requested"})
            kept_msg = f", {len(keep_result['kept_objects'])}개 보존" if keep_result["kept_objects"] else ""
            robot.update({
                "state": "sort_requested",
                "current_target_id": None,
                "message": f"최근 화면을 고정했습니다. 정리 대상 {len(keep_result['sortable_objects'])}개{kept_msg}",
                "target": None,
                "target_pose_preview": {
                    "snapshot": sortable_vision.get("snapshot"),
                    "object_count": len(keep_result["sortable_objects"]),
                    "kept_count": len(keep_result["kept_objects"]),
                    "shortages": [],
                    "remaining_summary": summarize_object_categories(keep_result["sortable_objects"]),
                    "frozen": True,
                },
                "task_progress": {"current": 0, "total": len(keep_result["sortable_objects"])},
            })
            publish_sort_task(task)
    elif target:
        should_execute_pick = is_pick_command(command)
        if should_execute_pick:
            ACTIVE_COMMAND_CONSUMED = True
        preview = make_target_pose_preview(target)
        candidate = make_target_candidate(command, target, preview)
        robot.update({
            "state": "target_locked" if should_execute_pick else "target_preview",
            "current_target_id": target.get("id"),
            "message": target_message(command, target) if should_execute_pick else "어떻게 해드릴까요?",
            "target": target,
            "target_pose_preview": preview,
            "task_progress": {
                "current": 0,
                "total": len(vision.get("objects") or []),
            },
        })
        if should_execute_pick:
            publish_target_candidate(candidate)
    elif command.get("raw_text") and is_pick_command(command):
        robot.update({
            "state": "waiting_target",
            "current_target_id": None,
            "message": "명령 조건에 맞는 물체를 찾는 중입니다.",
        })

    update_state("robot", robot)


def update_state(section, payload):
    with STATE_LOCK:
        APP_STATE[section] = payload
    if section == "vision":
        remember_vision_snapshot(payload)


def update_state_and_target(section, payload, broadcast=True):
    """Update APP_STATE for this section and (if broadcast) forward control
    actions to robot nodes via ROS topics.

    broadcast=False is used by /system/command subscription callbacks to
    avoid a self-loop (server.py both publishes and subscribes /system/command;
    inbound external messages already came over the wire and must not be
    rebroadcast).
    """
    global ACTIVE_COMMAND_ID, ACTIVE_COMMAND_CONSUMED, YOLO_PAUSED_FOR_SORT
    update_state(section, payload)
    if section == "command":
        # 진단 로그 — 자동 재실행 의심 시 source 추적용. broadcast=True는 capture_and_parse_command(웨이크워드)
        # 또는 HTTP API로 들어온 명령. broadcast=False는 외부 /system/command 토픽(stt_node 등)에서 옴.
        # 같은 raw_text로 다른 command_id가 짧은 간격에 두 번 들어오면 wake word 재트리거.
        cmd_source = "internal/api" if broadcast else "external_topic"
        prev_id = ACTIVE_COMMAND_ID
        new_id = payload.get("command_id") or f"manual_{int(time.time() * 1000)}"
        print(
            f"[robot_web] /command received src={cmd_source} id={new_id} action={payload.get('action')} "
            f"targets={payload.get('targets')} raw_text={(payload.get('raw_text') or '')[:80]!r} "
            f"prev_active_id={prev_id} prev_consumed={ACTIVE_COMMAND_CONSUMED}"
        )
        ACTIVE_COMMAND_ID = new_id
        if "command_id" not in payload:
            payload = {**payload, "command_id": ACTIVE_COMMAND_ID}
            update_state("command", payload)
        ACTIVE_COMMAND_CONSUMED = False
    if section == "command" and payload.get("action") == "stop":
        clear_pending_sort()
        # STOP cleanup — robot가 abort+HOME 복귀할 동안 server 측 잔재 state도
        # 모두 reset해서 다음 명령이 fresh vision/command로 처리되도록.
        # 이전엔 YOLO_PAUSED_FOR_SORT가 robot status idle 도착 전까지 True 유지 →
        # bbox 사라짐 / vision 갱신 안 됨. ACTIVE_COMMAND_* 잔재로 다음 sort
        # 명령에 이전 명령의 vision frame을 사용하던 회귀.
        YOLO_PAUSED_FOR_SORT = False
        ACTIVE_COMMAND_ID = None
        ACTIVE_COMMAND_CONSUMED = True
        with VISION_HISTORY_LOCK:
            VISION_HISTORY.clear()
        print("[robot_web] STOP cleanup: YOLO resumed, vision history cleared, command flags reset")
        if broadcast:
            # Forward STOP to robot_action_node / robot_sort_node so any
            # in-progress motion or batch can abort. Without this, local STT
            # parses "정지" / "스톱" / "멈춰" but only updates APP_STATE —
            # robot nodes never see it.
            publish_system_command(payload)
    if section in {"vision", "command"}:
        refresh_robot_target()
    if section == "vision":
        process_pending_sort_if_ready()


def read_state():
    with STATE_LOCK:
        return json.loads(json.dumps(APP_STATE, ensure_ascii=False))


def compute_connection_state():
    now = time.time()
    robot_age = (now - LAST_ROBOT_HEARTBEAT) if LAST_ROBOT_HEARTBEAT else None
    depth_age = (now - LAST_DEPTH_FRAME) if LAST_DEPTH_FRAME else None
    sim_age = (now - LAST_SIM_HEARTBEAT) if LAST_SIM_HEARTBEAT else None
    # /gz/joint_states가 최근 들어오면 Gazebo 시뮬 활성으로 판단. UI는 robot_connected 대신
    # 'Gazebo' 라벨로 pill 표시 — SIM에선 /dsr01/joint_states heartbeat 안 와도 연결로 간주.
    # /clock 기반 detection은 ros_gz_bridge가 /clock을 자동 bridge하지 않아 무용지물 (관측됨).
    sim_active = sim_age is not None and sim_age < ROBOT_HEARTBEAT_TIMEOUT_SEC
    return {
        "robot_connected": robot_age is not None and robot_age < ROBOT_HEARTBEAT_TIMEOUT_SEC,
        "depth_camera_online": depth_age is not None and depth_age < DEPTH_HEARTBEAT_TIMEOUT_SEC,
        "sim_active": sim_active,
        "robot_heartbeat_age_sec": round(robot_age, 2) if robot_age is not None else None,
        "depth_frame_age_sec": round(depth_age, 2) if depth_age is not None else None,
        "sim_heartbeat_age_sec": round(sim_age, 2) if sim_age is not None else None,
        "robot_heartbeat_topic": ROBOT_HEARTBEAT_TOPIC,
    }


def normalize_external_vision_payload(payload):
    vision = dict(payload or {})
    frame = vision.get("coordinate_frame") or vision.get("frame_id") or EXTERNAL_VISION_COORDINATE_FRAME
    unit = str(vision.get("coordinate_unit") or EXTERNAL_VISION_COORDINATE_UNIT).lower()
    objects = []
    for index, raw_obj in enumerate(vision.get("objects") or []):
        obj = dict(raw_obj)
        parsed = parse_detection_label(obj.get("class_name") or obj.get("label") or obj.get("name") or "")
        if not obj.get("category") and not parsed.get("ignored"):
            obj["category"] = parsed.get("category")
        if obj.get("color") is None and not parsed.get("ignored"):
            obj["color"] = parsed.get("color")
        if obj.get("shape") is None and not parsed.get("ignored"):
            obj["shape"] = parsed.get("shape")
        if not obj.get("name") and parsed.get("name"):
            obj["name"] = parsed.get("name")
        if not obj.get("id"):
            obj["id"] = make_detection_id(obj.get("color"), obj.get("category"), index + 1, obj.get("shape"), obj.get("name"))
        obj.setdefault("coordinate_frame", frame)
        obj.setdefault("coordinate_unit", unit)
        objects.append(obj)

    vision["objects"] = objects
    vision["total_count"] = vision.get("total_count", len(objects))
    vision["coordinate_frame"] = frame
    vision["coordinate_unit"] = unit
    if "frame_id" not in vision:
        vision["frame_id"] = frame
    return vision


def update_frame(kind, frame):
    with FRAME_LOCK:
        FRAMES[kind] = frame


def read_frame(kind):
    with FRAME_LOCK:
        return FRAMES.get(kind)


def _draw_objects_on_image(image, vision):
    try:
        import cv2
        import numpy as np
    except ImportError:
        return
    objects = (vision or {}).get("objects") or []
    source_width = (vision or {}).get("image_width") or image.shape[1]
    source_height = (vision or {}).get("image_height") or image.shape[0]
    scale_x = image.shape[1] / max(source_width, 1)
    scale_y = image.shape[0] / max(source_height, 1)
    for obj in objects:
        bbox = obj.get("bbox") or {}
        if not bbox:
            continue
        x1 = int((bbox.get("x_min") or bbox.get("x1") or bbox.get("left") or 0) * scale_x)
        y1 = int((bbox.get("y_min") or bbox.get("y1") or bbox.get("top") or 0) * scale_y)
        x2 = int((bbox.get("x_max") or bbox.get("x2") or (bbox.get("x", 0) + bbox.get("width", 0))) * scale_x)
        y2 = int((bbox.get("y_max") or bbox.get("y2") or (bbox.get("y", 0) + bbox.get("height", 0))) * scale_y)
        label = obj.get("name") or obj.get("category") or "object"
        conf = obj.get("confidence")
        if conf is not None:
            label = f"{label} {float(conf):.2f}"
        angle_deg = bbox.get("angle_deg")
        if angle_deg is not None and obj.get("grasp_yaw_offset_deg") is not None:
            label = f"{label} {float(angle_deg):.0f}deg"
        seen = obj.get("stable_seen_count")
        total = obj.get("stable_total_frames")
        if seen is not None and total:
            label = f"{label} [{seen}/{total}]"
        color = YOLO_CLASS_COLORS.get(obj.get("class_name")) or YOLO_CLASS_COLORS.get(obj.get("name"))
        color = color or DETECTION_COLOR_BGR.get(obj.get("color"), (0, 255, 0))
        points = bbox.get("points")
        if isinstance(points, list) and len(points) >= 3:
            try:
                pts = np.array(
                    [[int(float(p["x"]) * scale_x), int(float(p["y"]) * scale_y)] for p in points],
                    dtype=np.int32,
                )
                cv2.polylines(image, [pts], isClosed=True, color=color, thickness=2)
            except Exception:
                cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
        else:
            cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
        cv2.putText(image, label, (x1, max(18, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)


def save_sort_snapshot_image(command_id, stable_vision=None):
    frame_bytes = read_frame("color")
    if not frame_bytes:
        return None
    try:
        import cv2
        import numpy as np
        os.makedirs(SORT_SNAPSHOT_DIR, exist_ok=True)
        ts = time.strftime("%Y%m%d-%H%M%S", time.localtime())
        cid = str(command_id or "noid").replace("/", "_").replace(" ", "_")
        path = os.path.join(SORT_SNAPSHOT_DIR, f"sort_{ts}_{cid}.jpg")

        out_bytes = frame_bytes
        if stable_vision and (stable_vision.get("objects") or []):
            arr = np.frombuffer(frame_bytes, dtype=np.uint8)
            image = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if image is not None:
                _draw_objects_on_image(image, stable_vision)
                snap = stable_vision.get("snapshot") or {}
                header = f"sort {len(stable_vision.get('objects') or [])} objs"
                if snap.get("history_frames") is not None:
                    header += f" | hist {snap.get('history_frames')}f"
                if snap.get("dropped_unstable") is not None:
                    header += f" | dropped {snap.get('dropped_unstable')}"
                cv2.putText(image, header, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)
                ok, buf = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
                if ok:
                    out_bytes = buf.tobytes()

        with open(path, "wb") as fh:
            fh.write(out_bytes)
        print(f"[robot_web] Saved sort snapshot: {path}")
        return path
    except Exception as exc:
        print(f"[robot_web] Failed to save sort snapshot: {exc}")
        return None


def publish_wake_word_event(confidence=None):
    current = read_state().get("voice", {})
    update_state("voice", {
        "topic": "/voice/wake_word",
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "state": "detected",
        "event_id": int(current.get("event_id") or 0) + 1,
        "wake_word": WAKE_WORD_LABEL,
        "confidence": confidence,
    })


def update_voice_state(state, **extra):
    current = read_state().get("voice", {})
    payload = {
        "topic": current.get("topic", "/voice/wake_word"),
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "state": state,
        "event_id": int(current.get("event_id") or 0),
        "wake_word": current.get("wake_word"),
        "confidence": current.get("confidence"),
    }
    payload.update(extra)
    update_state("voice", payload)


def load_stt_tools():
    if SUNGYU_STT_DIR not in sys.path:
        sys.path.insert(0, SUNGYU_STT_DIR)
    try:
        from dotenv import load_dotenv
        load_dotenv(STT_ENV_FILE)
    except Exception as exc:
        print(f"[robot_web] dotenv load skipped: {exc}")
    from command_parser import parse_command
    from openai import OpenAI
    import numpy as np
    import sounddevice as sd
    return parse_command, OpenAI, np, sd


def load_openai_client():
    try:
        from dotenv import load_dotenv
        load_dotenv(STT_ENV_FILE)
    except Exception as exc:
        print(f"[robot_web] dotenv load skipped: {exc}")
    from openai import OpenAI
    return OpenAI()


# ---- info action handlers --------------------------------------------------

def _kma_base_datetime():
    """단기예보 (getVilageFcst) API의 base_date/base_time 계산.

    발표시각: 02, 05, 08, 11, 14, 17, 20, 23시. 각 발표 후 ~15분 이후 조회 가능.
    현재 시각보다 작거나 같은 발표시각 중 가장 최근 것을 선택.
    """
    now_epoch = time.time() - 15 * 60   # 15분 안전 마진
    now = time.localtime(now_epoch)
    hour = now.tm_hour
    # 현재 시각 이하 가장 큰 발표시각
    base_hour = None
    for bh in reversed(KMA_VILAGE_BASE_HOURS):
        if bh <= hour:
            base_hour = bh
            break
    if base_hour is None:
        # 오늘 02시 발표 전 (00~01:15) → 어제 23시 발표 사용
        yesterday = time.localtime(now_epoch - 86400)
        return (
            f"{yesterday.tm_year}{yesterday.tm_mon:02d}{yesterday.tm_mday:02d}",
            "2300",
        )
    return (
        f"{now.tm_year}{now.tm_mon:02d}{now.tm_mday:02d}",
        f"{base_hour:02d}00",
    )


def _resolve_grid(city_query: str):
    """도시명 → (nx, ny) 격자 좌표. 못 찾으면 default 도시 사용."""
    key = (city_query or "").strip().lower()
    if key in KMA_CITY_GRID:
        return key, KMA_CITY_GRID[key]
    # default
    fallback = WEATHER_DEFAULT_CITY.lower()
    return WEATHER_DEFAULT_CITY, KMA_CITY_GRID.get(fallback, (60, 127))


def _info_weather(city_query: str) -> str:
    """기상청 단기예보(getVilageFcst) API로 현재시각 가장 가까운 예보 슬롯 조회."""
    if not KMA_API_KEY:
        return "날씨 API 키가 설정되지 않았습니다. 환경변수 KMA_API_KEY를 등록해 주세요."

    city_name, (nx, ny) = _resolve_grid(city_query)
    base_date, base_time = _kma_base_datetime()

    try:
        import urllib.parse
        import urllib.request
        import urllib.error
        # 단기예보는 각 발표마다 3일치 항목이 많음. numOfRows 넉넉히.
        params = urllib.parse.urlencode({
            "serviceKey": KMA_API_KEY,
            "numOfRows": 1000,
            "pageNo": 1,
            "dataType": "JSON",
            "base_date": base_date,
            "base_time": base_time,
            "nx": nx,
            "ny": ny,
        })
        url = f"{KMA_API_URL}?{params}"
        with urllib.request.urlopen(url, timeout=8) as resp:
            data = json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", errors="replace")[:300]
        print(f"[robot_web] KMA HTTP {exc.code}: {body}")
        if exc.code == 401:
            return "날씨 API 키 인증 실패. data.go.kr 단기예보 서비스 활용신청 승인 확인 필요."
        return "날씨 정보를 가져오지 못했어요."
    except Exception as exc:
        print(f"[robot_web] KMA weather API failed: {exc}")
        return "날씨 정보를 가져오지 못했어요."

    try:
        items = (
            data.get("response", {})
                .get("body", {})
                .get("items", {})
                .get("item", [])
        )
        if not items:
            err_code = data.get("response", {}).get("header", {}).get("resultCode", "?")
            err_msg = data.get("response", {}).get("header", {}).get("resultMsg", "")
            print(f"[robot_web] KMA empty items: code={err_code} msg={err_msg}")
            return "날씨 정보를 받지 못했어요. (API 응답 비어 있음)"

        # 현재 시각에 가장 가까운 fcstDate+fcstTime 슬롯 찾기
        now = time.localtime()
        today_str = f"{now.tm_year}{now.tm_mon:02d}{now.tm_mday:02d}"
        target_hour = now.tm_hour
        # 예보는 매시각 (HH00) 단위. 현재 시각 이상의 가장 가까운 slot.
        slot_candidates = sorted({
            (item["fcstDate"], item["fcstTime"])
            for item in items
            if item.get("fcstDate") and item.get("fcstTime")
        })
        target_slot = None
        for date, hhmm in slot_candidates:
            if date > today_str or (date == today_str and int(hhmm[:2]) >= target_hour):
                target_slot = (date, hhmm)
                break
        if target_slot is None and slot_candidates:
            target_slot = slot_candidates[-1]
        if target_slot is None:
            return "예보 슬롯을 찾지 못했어요."
        fcst_date, fcst_time = target_slot

        # 해당 슬롯의 카테고리별 값
        slot_values = {
            item["category"]: item["fcstValue"]
            for item in items
            if item.get("fcstDate") == fcst_date and item.get("fcstTime") == fcst_time
        }
        temp = slot_values.get("TMP")           # 기온 °C
        sky = slot_values.get("SKY")            # 하늘상태 (1/3/4)
        pty = slot_values.get("PTY", "0")       # 강수형태
        humidity = slot_values.get("REH")       # 습도 %
        wind = slot_values.get("WSD")           # 풍속 m/s
        pop = slot_values.get("POP")            # 강수확률 %

        sky_label = KMA_SKY_LABELS.get(str(sky), "")
        pty_label = KMA_PTY_LABELS.get(str(pty), "")

        # 메시지 조립
        hour_label = f"{int(fcst_time[:2])}시"
        date_label = "오늘" if fcst_date == today_str else fcst_date
        prefix = f"{date_label} {hour_label} 기준 {city_name} 날씨는"

        parts = [prefix]
        if pty_label and pty_label != "강수 없음":
            parts.append(f"{pty_label},")
        elif sky_label:
            parts.append(f"{sky_label},")
        if temp is not None:
            parts.append(f"기온 {temp}도")
        if humidity is not None:
            parts.append(f", 습도 {humidity}퍼센트")
        if pop is not None and int(float(pop)) > 0:
            parts.append(f", 강수확률 {pop}퍼센트")
        if wind is not None and float(wind) >= 3.0:
            parts.append(f", 풍속 {wind}m/s")
        return " ".join(parts).replace(" ,", ",") + "입니다."
    except Exception as exc:
        print(f"[robot_web] KMA weather parse failed: {exc}")
        return "날씨 정보를 해석하지 못했어요."


def _info_time() -> str:
    now = time.localtime()
    weekday = ["월", "화", "수", "목", "금", "토", "일"][now.tm_wday]
    return f"지금은 {now.tm_mon}월 {now.tm_mday}일 {weekday}요일, {now.tm_hour}시 {now.tm_min}분입니다."


def _info_greeting() -> str:
    return "안녕하세요, 정비소 도우미 두비입니다. 무엇을 도와드릴까요?"


def _info_identity() -> str:
    return (
        "저는 정비소 도우미 두비예요. "
        "볼트, 너트, 공구를 인식해서 정리하고, 원하는 물건을 집어 드릴 수 있어요. "
        "예를 들어 빨간 너트 정리해줘, 망치 잡아줘 같은 명령을 하시면 돼요."
    )


def handle_info_command(command: dict) -> str:
    """action='info' 처리 — info_type별 응답 텍스트 반환."""
    info_type = (command.get("info_type") or "").strip().lower()
    if info_type == "weather":
        return _info_weather(command.get("info_query") or "")
    if info_type == "time":
        return _info_time()
    if info_type == "greeting":
        return _info_greeting()
    if info_type == "identity":
        return _info_identity()
    return "잘 알아듣지 못했어요. 다시 말씀해 주시겠어요?"


# ---- TTS -----------------------------------------------------------------

def synthesize_speech(text):
    if not TTS_ENABLED:
        raise RuntimeError("TTS disabled by ROBOT_TTS_ENABLED")

    text = str(text or "").strip()
    if not text:
        raise ValueError("empty TTS text")
    if len(text) > TTS_MAX_CHARS:
        text = text[:TTS_MAX_CHARS].rstrip() + "..."

    client = load_openai_client()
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


# 녹음 품질 파라미터 — VAD 동적 종료 + RMS amplitude 검증 + 무음 trim.
# 노이즈 환경(주변 사람 말소리)에선 VAD 단독으론 부족 — VAD가 음성 vs 무음만
# 구분하고 발화자를 식별 못함. 사용자는 mic 가까이 있어 amplitude(RMS)가 크고,
# 주변 발화자는 멀어 amplitude 작음 → AND 결합으로 사용자 발화만 추출.
STT_RECORD_SECONDS_MAX = float(os.environ.get("ROBOT_STT_RECORD_SECONDS_MAX", "8.0"))
STT_RECORD_SECONDS_MIN = float(os.environ.get("ROBOT_STT_RECORD_SECONDS_MIN", "1.0"))
STT_VAD_SILENCE_MS = int(os.environ.get("ROBOT_STT_VAD_SILENCE_MS", "1000"))
STT_VAD_MODE = int(os.environ.get("ROBOT_STT_VAD_MODE", "3"))  # 0~3, 3=most aggressive
# Frame RMS가 이 값 미만이면 VAD가 speech라 해도 무시 (원거리 발화자 거름)
# 16-bit int16 PCM: 무음 ~50, 일반 대화 ~500, 가까운 발화 ~2000+. 환경 맞춰 조정.
STT_VOICE_RMS_THRESHOLD = float(os.environ.get("ROBOT_STT_VOICE_RMS", "800.0"))
STT_TRIM_RMS_THRESHOLD = float(os.environ.get("ROBOT_STT_TRIM_RMS", "400.0"))
STT_TRIM_PADDING_MS = int(os.environ.get("ROBOT_STT_TRIM_PADDING_MS", "150"))


def record_fixed_seconds(sd, np):
    """webrtcvad 없을 때 fallback — 고정 시간 녹음. STT_RECORD_SECONDS_MAX 사용."""
    duration = STT_RECORD_SECONDS_MAX
    sample_count = int(STT_SAMPLE_RATE * duration)
    print(f"[robot_web] Recording (fixed {duration:.1f}s) on device={STT_DEVICE}")
    audio = sd.rec(
        sample_count,
        samplerate=STT_SAMPLE_RATE,
        channels=1,
        dtype="int16",
        device=STT_DEVICE,
    )
    sd.wait()
    return np.asarray(audio, dtype=np.int16).reshape(-1)


def record_with_vad(sd, np):
    """webrtcvad + RMS amplitude로 동적 녹음 — 노이즈 환경 (주변 발화자) 대응.

    프레임이 'user speech'로 인정되려면 다음 두 조건 모두 통과:
      - webrtcvad.is_speech == True (음성 활동 감지)
      - frame RMS > STT_VOICE_RMS_THRESHOLD (mic에 가까운 발화)

    user는 wake word 직후라 mic 가까이 → 큰 amplitude. 주변 발화자는 거리 멀어
    amplitude 작음 → VAD가 speech라 해도 RMS 컷오프로 제외.

    flow:
      1. 30ms 프레임 단위로 input stream 읽기
      2. 매 프레임 (VAD AND RMS) 검사 → user-speech 여부
      3. 첫 user-speech 프레임 이후 silence_ms 연속 silence → 종료
      4. MAX 도달 → 종료
      5. MIN 미만이면 종료 안 함 (시작 무음 동안 조기 종료 방어)
    """
    import webrtcvad
    vad = webrtcvad.Vad(STT_VAD_MODE)
    frame_ms = 30
    frame_samples = int(STT_SAMPLE_RATE * frame_ms / 1000)
    max_frames = int(STT_RECORD_SECONDS_MAX * 1000 / frame_ms)
    min_frames = int(STT_RECORD_SECONDS_MIN * 1000 / frame_ms)
    silence_threshold = int(STT_VAD_SILENCE_MS / frame_ms)

    print(
        f"[robot_web] Recording (VAD mode={STT_VAD_MODE}, "
        f"rms_threshold={STT_VOICE_RMS_THRESHOLD:.0f}, "
        f"max={STT_RECORD_SECONDS_MAX:.1f}s, silence_stop={STT_VAD_SILENCE_MS}ms) "
        f"on device={STT_DEVICE}"
    )

    chunks = []
    voiced_seen = False
    consecutive_silence = 0
    stop_reason = "max_reached"

    stream = sd.InputStream(
        samplerate=STT_SAMPLE_RATE, channels=1, dtype="int16",
        blocksize=frame_samples, device=STT_DEVICE,
    )
    stream.start()
    try:
        for i in range(max_frames):
            data, _ = stream.read(frame_samples)
            frame = np.asarray(data, dtype=np.int16).reshape(-1)
            chunks.append(frame.copy())
            vad_speech = vad.is_speech(frame.tobytes(), STT_SAMPLE_RATE)
            frame_rms = float(np.sqrt(np.mean(frame.astype(np.float64) ** 2)))
            is_user_speech = vad_speech and frame_rms > STT_VOICE_RMS_THRESHOLD
            if is_user_speech:
                voiced_seen = True
                consecutive_silence = 0
            else:
                consecutive_silence += 1
            if voiced_seen and consecutive_silence >= silence_threshold and (i + 1) >= min_frames:
                stop_reason = "silence_after_voice"
                break
    finally:
        stream.stop()
        stream.close()

    audio = np.concatenate(chunks).astype(np.int16) if chunks else np.zeros(0, dtype=np.int16)
    if not voiced_seen:
        print(
            f"[robot_web] Recording done: {len(audio)/STT_SAMPLE_RATE:.2f}s "
            f"({stop_reason}, no_user_voice — RMS 임계값 미달, "
            f"환경 조정 시 ROBOT_STT_VOICE_RMS 낮춰)"
        )
    else:
        print(f"[robot_web] Recording done: {len(audio)/STT_SAMPLE_RATE:.2f}s ({stop_reason})")
    return audio


def trim_silence(audio, np):
    """녹음 audio의 앞/뒤 무음을 RMS energy threshold로 제거.

    short command ('정지')처럼 짧은 발화에서 STT 정확도 향상. trim 후 padding_ms
    여유 추가해서 첫 음절/마지막 음절 안 짤리도록.
    """
    sr = STT_SAMPLE_RATE
    frame_ms = 20
    frame_samples = int(sr * frame_ms / 1000)
    n_frames = len(audio) // frame_samples
    if n_frames == 0:
        return audio
    frames = audio[:n_frames * frame_samples].reshape(n_frames, frame_samples)
    rms = np.sqrt(np.mean(frames.astype(np.float64) ** 2, axis=1))
    voiced = rms > STT_TRIM_RMS_THRESHOLD
    if not voiced.any():
        # 전체 무음 — 원본 그대로 (STT가 empty transcript 반환)
        return audio
    start_frame = int(np.argmax(voiced))
    end_frame = n_frames - int(np.argmax(voiced[::-1]))
    pad = int(sr * STT_TRIM_PADDING_MS / 1000)
    start_sample = max(0, start_frame * frame_samples - pad)
    end_sample = min(len(audio), end_frame * frame_samples + pad)
    trimmed = audio[start_sample:end_sample]
    original_sec = len(audio) / sr
    trimmed_sec = len(trimmed) / sr
    if abs(original_sec - trimmed_sec) > 0.05:
        print(f"[robot_web] Silence trimmed: {original_sec:.2f}s → {trimmed_sec:.2f}s")
    return trimmed


def record_command_audio(sd, np):
    """VAD 가용 시 동적 녹음 + 무음 trim. 미가용 시 고정 시간 녹음 + trim fallback."""
    try:
        import webrtcvad  # noqa: F401
        audio = record_with_vad(sd, np)
    except ImportError:
        print(
            "[robot_web] webrtcvad 미설치 — 고정 시간 녹음으로 fallback. "
            "동적 종료 사용하려면 `pip install webrtcvad` 후 server 재시작."
        )
        audio = record_fixed_seconds(sd, np)
    return trim_silence(audio, np)


def write_wav_temp(audio):
    tmp = NamedTemporaryFile(suffix=".wav", delete=False)
    tmp_path = tmp.name
    tmp.close()
    with wave.open(tmp_path, "wb") as wav_file:
        wav_file.setnchannels(1)
        wav_file.setsampwidth(2)
        wav_file.setframerate(STT_SAMPLE_RATE)
        wav_file.writeframes(audio.tobytes())
    return tmp_path


STT_DOMAIN_PROMPT = (
    "두비야, 정리해줘, 잡아줘, 들어줘, 정지, 멈춰, 스톱. "
    "색상: 빨간색, 파란색, 초록색. "
    "물건: 너트, 볼트, 공구. "
    "모양: 정사각형, 육각형, 십자. "
    "공구: 망치, 드라이버, 플라이어, 렌치, 몽키. "
    "수량: 1개, 2개, 3개 남기고. 빼고 정리해줘."
)


def transcribe_audio(OpenAI, audio):
    client = OpenAI()
    tmp_path = write_wav_temp(audio)
    try:
        with open(tmp_path, "rb") as audio_file:
            response = client.audio.transcriptions.create(
                model="gpt-4o-transcribe",
                file=audio_file,
                language="ko",
                prompt=STT_DOMAIN_PROMPT,
            )
        return response.text
    finally:
        Path(tmp_path).unlink(missing_ok=True)


def capture_and_parse_command():
    if not STT_ENABLED:
        update_voice_state("heard")
        return
    try:
        parse_command, OpenAI, np, sd = load_stt_tools()
        update_voice_state("recording")
        audio = record_command_audio(sd, np)
        if not len(audio):
            update_voice_state("error", error="empty_audio")
            return

        update_voice_state("transcribing")
        transcript = transcribe_audio(OpenAI, audio)
        print(f"[robot_web] STT transcript: {transcript}")

        update_voice_state("parsing", transcript=transcript)
        command = parse_command(transcript)
        update_state_and_target("command", command)
        update_voice_state("command_ready", transcript=transcript, command_id=command.get("command_id"))
        print(f"[robot_web] Command parsed: {json.dumps(command, ensure_ascii=False)}")
    except Exception as exc:
        update_voice_state("error", error=str(exc))
        print(f"[robot_web] STT command pipeline failed: {exc}")


def start_wake_word_listener():
    if not WAKE_WORD_ENABLED:
        print("[robot_web] Wake word listener disabled by ROBOT_WAKE_WORD_ENABLED.")
        return

    def listen():
        try:
            if WAKE_WORD_DIR not in sys.path:
                sys.path.insert(0, WAKE_WORD_DIR)
            from wakeup_word import WakeupWord
        except Exception as exc:
            print(f"[robot_web] Wake word import failed: {exc}")
            return

        if not os.path.exists(WAKE_WORD_MODEL):
            print(f"[robot_web] Wake word model not found: {WAKE_WORD_MODEL}")
            return

        try:
            detector = WakeupWord(
                model_path=WAKE_WORD_MODEL,
                threshold=WAKE_WORD_THRESHOLD,
                device=WAKE_WORD_DEVICE,
            )
        except Exception as exc:
            print(f"[robot_web] Wake word setup failed: {exc}")
            return

        print(
            f"[robot_web] Wake word listening: '{WAKE_WORD_LABEL}' "
            f"device={WAKE_WORD_DEVICE} threshold={WAKE_WORD_THRESHOLD}"
        )
        try:
            while True:
                detector.wait_for_wakeword()
                if MIC_MUTED:
                    print("[robot_web] Wake word detected but mic is muted — ignoring.")
                    continue
                publish_wake_word_event()
                print(f"[robot_web] Wake word detected: {WAKE_WORD_LABEL}")
                capture_and_parse_command()
        except Exception as exc:
            print(f"[robot_web] Wake word listener stopped: {exc}")
        finally:
            detector.stop_stream()

    threading.Thread(target=listen, daemon=True).start()


class RobotWebHandler(SimpleHTTPRequestHandler):
    def send_json(self, payload, status=200):
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def send_audio(self, audio, status=200):
        self.send_response(status)
        self.send_header("Content-Type", "audio/mpeg")
        self.send_header("Content-Length", str(len(audio)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(audio)

    def do_GET(self):
        if self.path == "/api/status":
            payload = read_state()
            payload["connection"] = compute_connection_state()
            payload["mic_muted"] = MIC_MUTED
            self.send_json(payload)
            return
        if self.path == "/api/camera/color.mjpg":
            self.stream_mjpeg("color")
            return
        if self.path == "/api/camera/depth.mjpg":
            self.stream_mjpeg("depth")
            return
        super().do_GET()

    def do_POST(self):
        if self.path == "/api/tts":
            length = int(self.headers.get("Content-Length", "0"))
            try:
                payload = json.loads(self.rfile.read(length).decode("utf-8"))
                audio = synthesize_speech(payload.get("text", ""))
                self.send_audio(audio)
            except Exception as exc:
                self.send_json({"ok": False, "error": str(exc)}, status=500)
            return

        if self.path == "/api/mic":
            # UI 마이크 잠금 — 로봇 동작 중 wake word 오작동 방지.
            # body: {"toggle": true} 또는 {"muted": bool}.
            global MIC_MUTED
            length = int(self.headers.get("Content-Length", "0"))
            try:
                body = json.loads(self.rfile.read(length).decode("utf-8")) if length else {}
            except json.JSONDecodeError:
                body = {}
            if body.get("toggle"):
                MIC_MUTED = not MIC_MUTED
            elif "muted" in body:
                MIC_MUTED = bool(body.get("muted"))
            print(f"[robot_web] Mic {'MUTED' if MIC_MUTED else 'UNMUTED'} (UI 요청)")
            self.send_json({"ok": True, "mic_muted": MIC_MUTED})
            return

        if self.path == "/api/stop":
            # UI STOP 버튼 — 음성 "두비야 멈춰"와 동등 동작.
            # /system/command action=stop 발행 → robot_action/sort_node가
            # multi-threaded ReentrantCallbackGroup으로 즉시 cancel + cleanup
            # (open gripper + HOME 복귀 + idle).
            try:
                stop_cmd = {
                    "topic": "/system/command",
                    "command_id": f"stop_{int(time.time() * 1000)}",
                    "raw_text": "STOP (UI 버튼)",
                    "action": "stop",
                    "primary_criteria": None,
                    "targets": [],
                    "exclude": [],
                    "keep": [],
                    "destinations": None,
                }
                # broadcast=True (default) → publish_system_command 자동 호출 +
                # APP_STATE.command 갱신 + clear_pending_sort.
                update_state_and_target("command", stop_cmd)
                self.send_json({"ok": True, "action": "stop"})
            except Exception as exc:
                self.send_json({"ok": False, "error": str(exc)}, status=500)
            return

        if self.path != "/api/command":
            self.send_json({"error": "not_found"}, status=404)
            return

        length = int(self.headers.get("Content-Length", "0"))
        try:
            payload = json.loads(self.rfile.read(length).decode("utf-8"))
            # Operator manual command from admin UI: text-only payload {"text": "..."}.
            # Run through GPT-4o parser to fill action/targets/exclude/keep, then
            # treat as a regular voice command. Already-parsed dicts (with "action")
            # bypass the parser for backward compatibility (e.g., STOP from UI).
            if isinstance(payload, dict) and "text" in payload and "action" not in payload:
                text = (payload.get("text") or "").strip()
                if not text:
                    self.send_json({"ok": False, "error": "empty_text"}, status=400)
                    return
                try:
                    parse_command, _, _, _ = load_stt_tools()
                    command = parse_command(text)
                    print(f"[robot_web] Operator typed command: {text!r} → parsed={json.dumps(command, ensure_ascii=False)}")
                    update_state_and_target("command", command)
                    self.send_json({"ok": True, "command": command})
                except Exception as exc:
                    print(f"[robot_web] Operator command parse failed: {exc}")
                    self.send_json({"ok": False, "error": f"parse_failed: {exc}"}, status=500)
                return
            update_state_and_target("command", payload)
            self.send_json({"ok": True})
        except json.JSONDecodeError as exc:
            self.send_json({"ok": False, "error": str(exc)}, status=400)

    def stream_mjpeg(self, kind):
        self.send_response(200)
        self.send_header("Age", "0")
        self.send_header("Cache-Control", "no-cache, private")
        self.send_header("Pragma", "no-cache")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()

        delay = 1.0 / max(STREAM_FPS, 1.0)
        while True:
            frame = read_frame(kind)
            if frame is None:
                time.sleep(0.1)
                continue

            try:
                self.wfile.write(b"--frame\r\n")
                self.wfile.write(b"Content-Type: image/jpeg\r\n")
                self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii"))
                self.wfile.write(frame)
                self.wfile.write(b"\r\n")
                time.sleep(delay)
            except (BrokenPipeError, ConnectionResetError):
                break


def start_ros_bridge():
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import CameraInfo, Image, JointState
        from std_msgs.msg import String
    except ImportError:
        print("[robot_web] ROS2 Python packages not found. Serving mock /api/status only.")
        return

    try:
        import cv2
        import numpy as np
        from cv_bridge import CvBridge
    except ImportError:
        cv2 = None
        np = None
        CvBridge = None
        print("[robot_web] cv2/cv_bridge not found. ROS JSON bridge is available, camera stream is disabled.")

    try:
        from ultralytics import YOLO
    except ImportError:
        YOLO = None

    class RobotWebBridge(Node):
        def __init__(self):
            global TARGET_CANDIDATE_PUBLISHER, SORT_TASK_PUBLISHER, SYSTEM_COMMAND_PUBLISHER, VISION_REFRESH_PUBLISHER
            super().__init__("robot_web_bridge")
            self.create_subscription(String, "/vision/detected_objects", self.on_vision, 10)
            self.create_subscription(String, "/system/command", self.on_command, 10)
            self.create_subscription(String, "/robot/status", self.on_robot, 10)
            self.create_subscription(String, "/voice/wake_word", self.on_voice, 10)
            self.create_subscription(JointState, ROBOT_HEARTBEAT_TOPIC, self.on_robot_heartbeat, 10)
            # SIM heartbeat — Gazebo가 publish하는 joint state 토픽. /clock은 ros_gz_bridge가
            # 자동 bridge하지 않아 안 옴. /gz/joint_states는 SIM 켜져있으면 ~7Hz로 publish.
            self.create_subscription(JointState, "/gz/joint_states", self.on_sim_heartbeat, 10)
            self.create_subscription(String, "/robot/refresh_vision_request", self.on_refresh_vision, 10)
            TARGET_CANDIDATE_PUBLISHER = self.create_publisher(String, "/robot/target_candidate", 10)
            SORT_TASK_PUBLISHER = self.create_publisher(String, "/robot/sort_task", 10)
            SYSTEM_COMMAND_PUBLISHER = self.create_publisher(String, "/system/command", 10)
            VISION_REFRESH_PUBLISHER = self.create_publisher(String, "/vision/refresh_response", 10)
            self.bridge = CvBridge() if CvBridge else None
            self.color_frame = None
            self.depth_frame = None
            self.intrinsics = None
            self.yolo_model = None
            if self.bridge:
                self.create_subscription(Image, COLOR_IMAGE_TOPIC, self.on_color_image, 10)
                self.create_subscription(Image, DEPTH_IMAGE_TOPIC, self.on_depth_image, 10)
                self.create_subscription(CameraInfo, CAMERA_INFO_TOPIC, self.on_camera_info, 10)
                self.setup_yolo()
            self.get_logger().info("Subscribed to /vision/detected_objects, /system/command, /robot/status, /voice/wake_word")
            self.get_logger().info("Publishing /robot/target_candidate and /robot/sort_task")
            if self.bridge:
                self.get_logger().info(f"Streaming color image topic: {COLOR_IMAGE_TOPIC}")
                self.get_logger().info(f"Streaming depth image topic: {DEPTH_IMAGE_TOPIC}")
                self.get_logger().info(f"Camera info topic: {CAMERA_INFO_TOPIC}")

        def setup_yolo(self):
            if not YOLO_ENABLED:
                self.get_logger().info("YOLO detection disabled by ROBOT_YOLO_ENABLED.")
                return
            if YOLO is None:
                self.get_logger().warn("ultralytics is not installed. YOLO bounding boxes are disabled.")
                return
            if not os.path.exists(YOLO_MODEL_PATH):
                self.get_logger().warn(f"YOLO model not found: {YOLO_MODEL_PATH}")
                return
            try:
                self.yolo_model = YOLO(YOLO_MODEL_PATH)
                if should_set_yolo_classes():
                    self.yolo_model.set_classes(YOLO_CLASSES)
                period = 1.0 / max(YOLO_FPS, 0.1)
                self.create_timer(period, self.run_yolo_detection)
                self.get_logger().info(f"YOLO model loaded: {YOLO_MODEL_PATH}")
                if should_set_yolo_classes():
                    self.get_logger().info(f"YOLO text classes: {YOLO_CLASSES}")
                self.get_logger().info(f"YOLO label schema: {YOLO_LABEL_SCHEMA}")
            except Exception as exc:
                self.yolo_model = None
                self.get_logger().warn(f"YOLO model load failed: {exc}")

        def parse_json(self, msg, section):
            try:
                payload = json.loads(msg.data)
                if section == "vision":
                    payload = normalize_external_vision_payload(payload)
                if section == "robot":
                    sync_yolo_pause_from_robot(payload)
                # broadcast=False: this came from an external publisher already on
                # the wire, so we must not rebroadcast (would loop on /system/command).
                update_state_and_target(section, payload, broadcast=False)
            except json.JSONDecodeError as exc:
                self.get_logger().warn(f"Invalid JSON on {section}: {exc}")

        def on_vision(self, msg):
            self.parse_json(msg, "vision")

        def on_command(self, msg):
            self.parse_json(msg, "command")

        def on_robot(self, msg):
            self.parse_json(msg, "robot")

        def on_voice(self, msg):
            try:
                payload = json.loads(msg.data)
            except json.JSONDecodeError:
                payload = {"wake_word": msg.data}

            current = read_state().get("voice", {})
            update_state("voice", {
                "topic": payload.get("topic", "/voice/wake_word"),
                "timestamp": payload.get("timestamp", time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())),
                "state": payload.get("state", "detected"),
                "event_id": int(current.get("event_id") or 0) + 1,
                "wake_word": payload.get("wake_word", "두비야"),
                "confidence": payload.get("confidence"),
            })

        def on_camera_info(self, msg):
            self.intrinsics = {
                "fx": msg.k[0],
                "fy": msg.k[4],
                "ppx": msg.k[2],
                "ppy": msg.k[5],
            }

        def on_robot_heartbeat(self, msg):
            global LAST_ROBOT_HEARTBEAT
            LAST_ROBOT_HEARTBEAT = time.time()

        def on_sim_heartbeat(self, msg):
            # /gz/joint_states 수신 시 SIM 활성. compute_connection_state가 마지막
            # 수신 시각으로 sim_active 판단해 UI Robot pill을 'Gazebo'로 표시.
            global LAST_SIM_HEARTBEAT
            LAST_SIM_HEARTBEAT = time.time()

        def encode_jpeg(self, image):
            # 송출 해상도 다운샘플 (큰 이미지 → CPU 부하 ↓)
            if STREAM_MAX_WIDTH > 0 and image.shape[1] > STREAM_MAX_WIDTH:
                scale = STREAM_MAX_WIDTH / image.shape[1]
                new_w = STREAM_MAX_WIDTH
                new_h = int(image.shape[0] * scale)
                image = cv2.resize(image, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
            ok, buffer = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY])
            if not ok:
                return None
            return buffer.tobytes()

        def on_color_image(self, msg):
            # 카메라 메시지는 30Hz로 들어오지만 송출 스트림은 STREAM_FPS (기본 15) 제한.
            # 매 메시지 인코딩하면 CPU 낭비 — interval 미만이면 raw frame만 갱신하고 인코딩 skip.
            if not self.bridge:
                return
            try:
                image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
                self.color_frame = image
                now = time.time()
                if now - getattr(self, "_color_last_encode", 0.0) < 1.0 / STREAM_FPS:
                    return
                self._color_last_encode = now
                frame = self.encode_jpeg(image)
                if frame:
                    update_frame("color", frame)
            except Exception as exc:
                self.get_logger().warn(f"Color image conversion failed: {exc}")

        def on_depth_image(self, msg):
            global LAST_DEPTH_FRAME
            LAST_DEPTH_FRAME = time.time()
            if not self.bridge:
                return
            try:
                depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
                self.depth_frame = depth
                now = time.time()
                if now - getattr(self, "_depth_last_encode", 0.0) < 1.0 / STREAM_FPS:
                    return
                self._depth_last_encode = now
                colorized = self.colorize_depth(depth)
                self.draw_detections(colorized)
                frame = self.encode_jpeg(colorized)
                if frame:
                    update_frame("depth", frame)
            except Exception as exc:
                self.get_logger().warn(f"Depth image conversion failed: {exc}")

        def colorize_depth(self, depth):
            depth = np.nan_to_num(depth, nan=0.0, posinf=0.0, neginf=0.0)
            if depth.dtype != np.uint8:
                depth = cv2.normalize(depth, None, 0, 255, cv2.NORM_MINMAX)
                depth = depth.astype(np.uint8)
            return cv2.applyColorMap(depth, cv2.COLORMAP_TURBO)

        def get_depth_at(self, x, y):
            """patch 내 가장 가까운 객체 표면 depth 반환 (nut top 쪽).

            너트 중앙 hole로 광선이 통과해 테이블 depth가 섞이는 문제 +
            tilted 객체의 측면이 섞이는 문제 회피.

            sanity range filter (150~2500mm) — gz depth render edge effect로
            depth 1mm 같은 노이즈 outlier가 들어오면 percentile이 그걸 잡아
            obj.z = 카메라 높이로 폭주 → 로봇 솟구치는 회귀 방어.
            카메라 near clip 180mm, workspace 거리 200~1000mm 범위.

            5th percentile + range filter — 노이즈 outlier 제거 후 closer-cluster
            대표값. 너트 hole 통과 테이블 픽셀(보통 220~240mm)은 nut top(200~225mm)
            보다 멀어 자연스럽게 percentile 하위로 밀려남."""
            if self.depth_frame is None:
                return None
            h, w = self.depth_frame.shape[:2]
            for radius in (2, 5, 10, 20):
                x1, y1 = max(0, x - radius), max(0, y - radius)
                x2, y2 = min(w, x + radius + 1), min(h, y + radius + 1)
                patch = self.depth_frame[y1:y2, x1:x2]
                # Range filter: 카메라 near clip 180mm 이상, 1m 이내 (workspace).
                # patch 자체에 NaN이 있으면 비교 결과도 False라 자동 제외.
                valid = patch[(patch >= 150) & (patch <= 1000)]
                if len(valid) >= 5:
                    return float(np.percentile(valid, 5))
            return None

        def pixel_to_3d(self, x, y, z_mm):
            if self.intrinsics is None:
                return None
            x_mm = (x - self.intrinsics["ppx"]) * z_mm / self.intrinsics["fx"]
            y_mm = (y - self.intrinsics["ppy"]) * z_mm / self.intrinsics["fy"]
            return x_mm, y_mm, z_mm

        def scalar(self, value):
            if hasattr(value, "item"):
                return value.item()
            return value

        def array_values(self, value):
            if hasattr(value, "detach"):
                value = value.detach().cpu().numpy()
            return value

        def extract_yolo_detections(self, result):
            detections = []
            # OBB models populate BOTH result.obb (oriented) AND result.boxes
            # (axis-aligned shadow of the same OBB). Iterating both produces
            # duplicate bboxes per object. Prefer obb when present.
            obb = getattr(result, "obb", None)
            obb_has_entries = obb is not None and len(obb) > 0
            boxes = getattr(result, "boxes", None)
            if boxes is not None and not obb_has_entries:
                for box in boxes:
                    cls_index = int(self.scalar(box.cls[0] if hasattr(box.cls, "__len__") else box.cls))
                    conf = float(self.scalar(box.conf[0] if hasattr(box.conf, "__len__") else box.conf))
                    x1, y1, x2, y2 = map(int, self.array_values(box.xyxy[0]))
                    detections.append({
                        "class_name": result.names[cls_index],
                        "x1": x1,
                        "y1": y1,
                        "x2": x2,
                        "y2": y2,
                        "confidence": conf,
                        "bbox_mode": "xyxy",
                    })

            if obb_has_entries:
                for box in obb:
                    cls_index = int(self.scalar(box.cls[0] if hasattr(box.cls, "__len__") else box.cls))
                    conf = float(self.scalar(box.conf[0] if hasattr(box.conf, "__len__") else box.conf))
                    points = None
                    if hasattr(box, "xyxyxyxy"):
                        points = self.array_values(box.xyxyxyxy[0]).reshape(-1, 2)
                    angle_deg = None
                    obb_w = None
                    obb_h = None
                    if hasattr(box, "xywhr"):
                        try:
                            xywhr = self.array_values(box.xywhr[0])
                            obb_w = float(xywhr[2])
                            obb_h = float(xywhr[3])
                            angle_deg = math.degrees(float(xywhr[4]))
                        except Exception:
                            angle_deg = None
                    if points is not None:
                        x1, y1 = points.min(axis=0)
                        x2, y2 = points.max(axis=0)
                        obb_points = [{"x": round(float(x), 1), "y": round(float(y), 1)} for x, y in points]
                    else:
                        x1, y1, x2, y2 = map(float, self.array_values(box.xyxy[0]))
                        obb_points = None
                    detections.append({
                        "class_name": result.names[cls_index],
                        "x1": int(x1),
                        "y1": int(y1),
                        "x2": int(x2),
                        "y2": int(y2),
                        "confidence": conf,
                        "bbox_mode": "obb",
                        "obb_points": obb_points,
                        "obb_angle_deg": angle_deg,
                        "obb_w": obb_w,
                        "obb_h": obb_h,
                    })
            return detections

        def _build_yolo_payload(self):
            """현재 color/depth 프레임으로 YOLO 1회 실행 → vision payload dict.

            pause flag와 무관하게 작동 — caller가 호출 여부 결정. sort 진행
            중에도 sort_node가 refresh 요청을 보내면 즉시 fresh detection을
            만들어 응답해야 하므로 분리 (yun branch 검증 패턴).
            """
            if self.yolo_model is None or self.color_frame is None:
                return None
            image = self.color_frame.copy()
            height, width = image.shape[:2]
            results = self.yolo_model(
                image,
                verbose=False,
                iou=YOLO_IOU,
                conf=YOLO_CONF,
                agnostic_nms=YOLO_AGNOSTIC_NMS,
            )
            objects = []
            detections = []
            for result in results:
                detections.extend(self.extract_yolo_detections(result))

            detections.sort(key=lambda item: (item["class_name"], item["x1"], item["y1"]))
            class_counts = {}
            for detection in detections:
                cls_name = detection["class_name"]
                parsed = parse_detection_label(cls_name)
                if parsed.get("ignored"):
                    continue

                x1 = detection["x1"]
                y1 = detection["y1"]
                x2 = detection["x2"]
                y2 = detection["y2"]
                conf = detection["confidence"]
                cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
                z_mm = self.get_depth_at(cx, cy)
                if not z_mm:
                    # SIM: Gazebo 카메라 frustum/range 밖의 픽셀은 NaN으로 옴 →
                    # 같은 객체에 대해 frame마다 spam됨. throttle로 5초당 한 번만.
                    self.get_logger().warn(
                        f"YOLO {cls_name} at ({cx},{cy}): no depth, dropping",
                        throttle_duration_sec=5.0,
                    )
                    continue
                coords = self.pixel_to_3d(cx, cy, z_mm)
                color_name = parsed.get("color")
                shape = parsed.get("shape")
                category = parsed.get("category")
                class_counts[cls_name] = class_counts.get(cls_name, 0) + 1
                object_id = make_detection_id(color_name, category, class_counts[cls_name], shape, parsed.get("name"))
                coordinates = {
                    "x": round(coords[0], 1) if coords else cx,
                    "y": round(coords[1], 1) if coords else cy,
                    "z": round(coords[2], 1) if coords else (round(z_mm, 1) if z_mm else 0),
                }
                bbox = {
                    "x_min": x1,
                    "y_min": y1,
                    "x_max": x2,
                    "y_max": y2,
                    "width": x2 - x1,
                    "height": y2 - y1,
                    "cx": cx,
                    "cy": cy,
                    "mode": detection["bbox_mode"],
                }
                if detection.get("obb_points"):
                    bbox["points"] = detection["obb_points"]
                obb_angle_deg = detection.get("obb_angle_deg")
                if obb_angle_deg is not None:
                    bbox["angle_deg"] = round(float(obb_angle_deg), 2)
                if detection.get("obb_w") is not None:
                    bbox["obb_w"] = round(float(detection["obb_w"]), 1)
                if detection.get("obb_h") is not None:
                    bbox["obb_h"] = round(float(detection["obb_h"]), 1)
                grasp_yaw_offset_deg = normalize_grasp_yaw_deg(obb_angle_deg, category, parsed.get("name") or cls_name)
                obj_record = {
                    "id": object_id,
                    "category": category,
                    "name": parsed.get("name") or cls_name,
                    "class_name": cls_name,
                    "color": color_name,
                    "shape": shape,
                    "confidence": round(conf, 4),
                    "bbox": bbox,
                    "pixel": {"x": cx, "y": cy},
                    "depth_mm": z_mm,
                    "coordinate_frame": VISION_COORDINATE_FRAME,
                    "coordinate_unit": VISION_COORDINATE_UNIT,
                    "coordinates": coordinates,
                }
                if grasp_yaw_offset_deg is not None:
                    obj_record["grasp_yaw_offset_deg"] = grasp_yaw_offset_deg
                objects.append(obj_record)

            return {
                "topic": "/vision/detected_objects",
                "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                "frame_id": VISION_COORDINATE_FRAME,
                "coordinate_frame": VISION_COORDINATE_FRAME,
                "coordinate_unit": VISION_COORDINATE_UNIT,
                "image_width": width,
                "image_height": height,
                "total_count": len(objects),
                "objects": objects,
            }

        def run_yolo_detection(self):
            if YOLO_PAUSED_FOR_SORT:
                return
            try:
                payload = self._build_yolo_payload()
                if payload is not None:
                    update_state_and_target("vision", payload)
            except Exception as exc:
                self.get_logger().warn(f"YOLO detection failed: {exc}")

        def on_refresh_vision(self, msg):
            """sort_node fresh-detection request handler — pause 무관 1회 실행 후 응답.

            robot_sort_node가 매 item 사이 ORIGIN_POS 복귀 후 호출 — 가장
            최근 color/depth 프레임으로 fresh YOLO detection을 한 번 돌려
            /vision/refresh_response로 publish. APP_STATE도 함께 갱신해
            UI / vision_history snapshot에도 반영.
            """
            try:
                payload = self._build_yolo_payload()
                if payload is None:
                    self.get_logger().warn("Refresh vision: YOLO model/frame not ready")
                    return
                payload["topic"] = "/vision/refresh_response"
                update_state_and_target("vision", payload)
                publisher = VISION_REFRESH_PUBLISHER
                if publisher is None:
                    self.get_logger().warn("Refresh vision: publisher not ready")
                    return
                out = String()
                out.data = json.dumps(payload, ensure_ascii=False)
                publisher.publish(out)
                self.get_logger().info(f"Refresh vision frame published: {payload['total_count']} objects")
            except Exception as exc:
                self.get_logger().warn(f"Refresh vision failed: {exc}")

        def draw_detections(self, image):
            if YOLO_PAUSED_FOR_SORT:
                return
            vision = read_state().get("vision", {})
            source_width = vision.get("image_width") or image.shape[1]
            source_height = vision.get("image_height") or image.shape[0]
            scale_x = image.shape[1] / max(source_width, 1)
            scale_y = image.shape[0] / max(source_height, 1)
            for obj in vision.get("objects", []):
                bbox = obj.get("bbox") or {}
                if not bbox:
                    continue
                x1 = int((bbox.get("x_min") or bbox.get("x1") or bbox.get("left") or 0) * scale_x)
                y1 = int((bbox.get("y_min") or bbox.get("y1") or bbox.get("top") or 0) * scale_y)
                x2 = int((bbox.get("x_max") or bbox.get("x2") or (bbox.get("x", 0) + bbox.get("width", 0))) * scale_x)
                y2 = int((bbox.get("y_max") or bbox.get("y2") or (bbox.get("y", 0) + bbox.get("height", 0))) * scale_y)
                label = obj.get("name") or obj.get("category") or "object"
                conf = obj.get("confidence")
                if conf is not None:
                    label = f"{label} {float(conf):.2f}"
                color = YOLO_CLASS_COLORS.get(obj.get("class_name")) or YOLO_CLASS_COLORS.get(obj.get("name"))
                color = color or DETECTION_COLOR_BGR.get(obj.get("color"), (0, 255, 0))
                cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
                cv2.putText(image, label, (x1, max(18, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

    def spin():
        rclpy.init()
        node = RobotWebBridge()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    threading.Thread(target=spin, daemon=True).start()


def main():
    os.chdir(os.path.dirname(os.path.abspath(__file__)))
    start_ros_bridge()
    start_wake_word_listener()
    server = ThreadingHTTPServer((HOST, PORT), RobotWebHandler)
    print(f"[robot_web] Serving on http://127.0.0.1:{PORT}")
    print("[robot_web] API: GET /api/status")
    print("[robot_web] Camera: GET /api/camera/color.mjpg")
    print("[robot_web] Camera: GET /api/camera/depth.mjpg")
    print(f"[robot_web] YOLO: {'enabled' if YOLO_ENABLED else 'disabled'} ({YOLO_MODEL_PATH})")
    print(f"[robot_web] YOLO label schema: {YOLO_LABEL_SCHEMA}, set_classes={YOLO_SET_CLASSES}")
    print(f"[robot_web] Vision coordinates: frame={VISION_COORDINATE_FRAME} unit={VISION_COORDINATE_UNIT}")
    print(f"[robot_web] External vision default: frame={EXTERNAL_VISION_COORDINATE_FRAME} unit={EXTERNAL_VISION_COORDINATE_UNIT}")
    print(f"[robot_web] Wake word: {'enabled' if WAKE_WORD_ENABLED else 'disabled'} ({WAKE_WORD_MODEL})")
    print(f"[robot_web] STT: {'enabled' if STT_ENABLED else 'disabled'} record={STT_RECORD_SECONDS:.1f}s device={STT_DEVICE}")
    print(f"[robot_web] Health check: robot heartbeat topic={ROBOT_HEARTBEAT_TOPIC} timeout={ROBOT_HEARTBEAT_TIMEOUT_SEC:.1f}s, depth timeout={DEPTH_HEARTBEAT_TIMEOUT_SEC:.1f}s")
    server.serve_forever()


if __name__ == "__main__":
    main()
