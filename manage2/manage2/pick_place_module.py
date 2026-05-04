"""pick_place_module.py — Module 2: Vision 데이터 + LLM 명령 → 픽 앤 플레이스

입력:
    vision_data : Interface 1 dict — Vision 모듈이 출력하는 감지 결과
    command     : Interface 2 dict — LLM이 파싱한 사용자 명령
    bin_positions : {item_label: [x,y,z,a,b,c]} — 슬롯 좌표 매핑
        - 키 형식: "{색}_{모양}_{종류}" 한국어 라벨 (예: "빨강_사각_너트")
        - None이면 Firebase prosess1 전체(32 step: 너트 16 + 볼트 16)를 동적 조회
        - Firebase 실패 시 하단 주석 _HARDCODED_BIN_POSITIONS 활성화하여 사용
    status_emitter : StatusEmitter — Interface 3 (Robot Status) 발행기
        - 기본: stdout에 한 줄 JSON
        - 통합 시: ROS2 publisher 등을 callable로 주입 (StatusEmitter docstring 참조)

흐름:
    1. command.action 분기:
         - "sort"  → 정리 실행 (_execute_sort)
         - "stop"  → 즉시 중단 신호 (실행 시작 전이면 no-op)
         - 그 외   → 경고 후 종료 ("prepare" 등은 향후 Stage 3에서 추가)
    2. _execute_sort:
         a. vision_data.objects 중 command.targets 카테고리이고 command.exclude에
            매칭되지 않는 객체만 필터.
            exclude entry 형식:
              - 카테고리 전체:  "nut" / "bolt" / "tool"
              - 부품 구체 라벨: "<color>_<shape>_<category>"  예: "yellow_square_nut"
              - 도구 구체 라벨: "tool_<name>"                예: "tool_wrench"
         b. 각 객체별 매핑:
              - 너트/볼트: (color, shape, category) → "빨강_사각_너트" 한국어 라벨
                          → bin_positions 직접 조회 (Firebase prosess1)
                          (LLM destinations/primary_criteria는 사용 안 함 — 16슬롯 매핑이라)
              - 도구: LLM destinations["tool"] 라벨 사용
         c. pick & place 시퀀스 실행
"""

import json
import os
import sys
import time
from datetime import datetime, timezone
from typing import Callable, Optional, Union

import rclpy
import DR_init

# manage2/ 폴더를 sys.path 추가 (gripper_modbus용)
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

import gripper_modbus as gm  # noqa: E402

# ── 환경 ──────────────────────────────────────────────────────────────────
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"
# 클래스 안에서 직접 접근 시 name mangling 발생 → setattr로 우회 (모듈 레벨에선 무관하지만 일관성 위해)
setattr(DR_init, "__dsr__id", ROBOT_ID)
setattr(DR_init, "__dsr__model", ROBOT_MODEL)

VELOCITY = 80
ACC      = 120

ORIGIN_POS = [459.99, -30.0, 445.90, 87.55, 179.97, 85.15]

JSON_KEY = os.path.join(_THIS_DIR, 'config', 'serviceAccountKey.json')
DB_URL   = 'https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app'


# ── 한↔영 라벨 매핑 ─────────────────────────────────────────────────────
# Vision 모듈은 영문 (red/triangle/nut), Firebase의 item 필드는 한글(빨강/삼각/너트)
# → 영문 색·모양·카테고리를 합쳐 한글 item 라벨을 만들어 Firebase 좌표 직접 조회.
_COLOR_KR    = {"red": "빨강", "blue": "파랑", "green": "초록", "yellow": "노랑"}
_SHAPE_KR    = {"triangle": "삼각", "square": "사각", "hexagon": "육각", "cross": "십자"}
_CATEGORY_KR = {"nut": "너트", "bolt": "볼트"}

# exclude entry 파싱용 — 키워드가 어느 차원인지 판별
_KNOWN_COLORS     = set(_COLOR_KR.keys())     # {"red","blue","green","yellow"}
_KNOWN_SHAPES     = set(_SHAPE_KR.keys())     # {"triangle","square","hexagon","cross"}
_KNOWN_CATEGORIES = {"nut", "bolt", "tool"}


def _build_item_label(color: str, shape: str, category: str):
    """('red','triangle','nut') → '빨강_삼각_너트'. 매핑 실패 시 None."""
    c = _COLOR_KR.get(color)
    s = _SHAPE_KR.get(shape)
    t = _CATEGORY_KR.get(category)
    if not (c and s and t):
        return None
    return f"{c}_{s}_{t}"


# ── 하드코딩 fallback (Firebase 실패 시 활성화) — 현재 비활성 ────────────
# 2026-05-04 기준 prosess1 32 step 스냅샷 (16 너트 + 16 볼트).
# 활성화하려면 load_bin_positions_from_firebase의 except 블록에서 이 dict를 리턴.
# _HARDCODED_BIN_POSITIONS = {
#     "빨강_삼각_너트": [313.76, -372.89, 323.73, 128.51, 175.19, 132.70],  # step0
#     "빨강_사각_너트": [313.76, -435.84, 323.79, 128.51, 175.20, 132.70],  # step1
#     "빨강_육각_너트": [313.78, -499.58, 323.78, 128.53, 175.19, 132.71],  # step2
#     "빨강_십자_너트": [313.73, -561.92, 323.89, 128.55, 175.20, 132.73],  # step3
#     "파랑_삼각_너트": [225.52, -374.68, 323.75, 128.51, 175.19, 132.70],  # step4
#     "파랑_사각_너트": [225.53, -434.34, 323.74, 128.51, 175.19, 132.70],  # step5
#     "파랑_육각_너트": [225.55, -505.03, 323.77, 128.52, 175.19, 132.71],  # step6
#     "파랑_십자_너트": [225.53, -558.24, 323.75, 128.51, 175.19, 132.70],  # step7
#     "초록_삼각_너트": [139.02, -374.82, 323.75, 128.52, 175.19, 132.71],  # step8
#     "초록_사각_너트": [139.07, -433.00, 323.74, 128.52, 175.19, 132.70],  # step9
#     "초록_육각_너트": [139.04, -497.05, 323.76, 128.52, 175.19, 132.71],  # step10
#     "초록_십자_너트": [139.04, -557.57, 323.76, 128.53, 175.19, 132.71],  # step11
#     "노랑_삼각_너트": [ 54.21, -369.50, 323.74, 128.52, 175.19, 132.70],  # step12
#     "노랑_사각_너트": [ 54.21, -424.44, 323.72, 128.50, 175.18, 132.68],  # step13
#     "노랑_육각_너트": [ 54.21, -495.33, 323.73, 128.51, 175.19, 132.69],  # step14
#     "노랑_십자_너트": [ 54.22, -555.87, 323.74, 128.50, 175.19, 132.68],  # step15
#     "빨강_삼각_볼트": [-32.81, -367.48, 323.71, 128.47, 175.18, 132.65],  # step16
#     "빨강_사각_볼트": [-28.74, -426.20, 323.70, 128.46, 175.18, 132.64],  # step17
#     "빨강_육각_볼트": [-32.26, -492.32, 323.76, 128.54, 175.19, 132.73],  # step18
#     "빨강_십자_볼트": [-26.22, -557.89, 323.70, 128.46, 175.18, 132.65],  # step19
#     "파랑_삼각_볼트": [-116.73, -370.16, 323.72, 128.49, 175.18, 132.67],  # step20
#     "파랑_사각_볼트": [-116.74, -435.86, 323.71, 128.48, 175.19, 132.66],  # step21
#     "파랑_육각_볼트": [-116.74, -495.73, 323.70, 128.46, 175.18, 132.65],  # step22
#     "파랑_십자_볼트": [-116.69, -553.04, 323.68, 128.47, 175.18, 132.65],  # step23
#     "초록_삼각_볼트": [-200.67, -368.44, 323.72, 128.49, 175.19, 132.68],  # step24
#     "초록_사각_볼트": [-200.70, -422.30, 323.75, 128.53, 175.19, 132.72],  # step25
#     "초록_육각_볼트": [-200.69, -495.07, 323.75, 128.53, 175.19, 132.71],  # step26
#     "초록_십자_볼트": [-200.66, -548.81, 323.78, 128.61, 175.19, 132.79],  # step27
#     "노랑_삼각_볼트": [-279.66, -366.08, 323.73, 128.49, 175.19, 132.68],  # step28
#     "노랑_사각_볼트": [-279.66, -424.95, 323.73, 128.49, 175.19, 132.67],  # step29
#     "노랑_육각_볼트": [-279.66, -490.35, 323.74, 128.54, 175.19, 132.73],  # step30
#     "노랑_십자_볼트": [-279.66, -546.82, 323.81, 128.56, 175.19, 132.74],  # step31
# }


def load_bin_positions_from_firebase() -> dict:
    """Firebase prosess1의 모든 step을 item 라벨로 인덱싱한 dict 리턴.
    예: {"빨강_삼각_너트": [x,y,z,a,b,c], ..., "노랑_십자_볼트": [...]}
    """
    import firebase_admin
    from firebase_admin import credentials, db
    if not firebase_admin._apps:
        firebase_admin.initialize_app(credentials.Certificate(JSON_KEY), {'databaseURL': DB_URL})
    p1 = db.reference('factory_operations/prosess1').get()
    if isinstance(p1, list):
        steps = [v for v in p1 if v is not None]
    elif isinstance(p1, dict):
        steps = [v for k, v in sorted(p1.items(), key=lambda kv: int(kv[0])) if v is not None]
    else:
        return {}

    bins = {}
    for s in steps:
        item = s.get("item")
        if item:
            bins[item] = [s["x"], s["y"], s["z"], s["a"], s["b"], s["c"]]
    return bins


# ── Interface 3 (Robot Status) emitter ─────────────────────────────────
class StatusEmitter:
    """Interface 3 형식의 robot status dict를 채널에 발행.

    채널:
      - "stdout" (기본): dict를 한 줄 JSON으로 print. 통합 전 테스트용.
      - callable(dict): 통합팀이 ROS2 publisher 등 임의 채널 주입 시 dict 그대로 전달.

    ROS2 통합 시점에 사용 예:
        pub = node.create_publisher(String, "/robot/status", 10)
        emitter = StatusEmitter(channel=lambda d: pub.publish(
            String(data=json.dumps(d, ensure_ascii=False))
        ))
        executor = PickPlaceExecutor(status_emitter=emitter)
    """

    TOPIC = "/robot/status"

    def __init__(self, channel: Union[str, Callable[[dict], None]] = "stdout"):
        self.channel = channel
        self._task_total = 0
        self._task_current = 0
        self._raw_text = ""

    def begin_task(self, total: int, raw_text: str = ""):
        """새 sort 사이클 시작 시 호출. 진행률 카운터 초기화 + raw_text 보관."""
        self._task_total = total
        self._task_current = 0
        self._raw_text = raw_text or ""

    def advance(self):
        """객체 한 개 처리 시작 시 호출. task_progress.current += 1."""
        self._task_current += 1

    def emit(self, state: str, message: str = "", current_target_id: Optional[str] = None):
        """Interface 3 dict 생성 후 채널로 발행."""
        payload = {
            "topic": self.TOPIC,
            "timestamp": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "state": state,
            "current_target_id": current_target_id,
            "task_progress": {
                "current": self._task_current,
                "total": self._task_total,
            },
            "message": message,
            "raw_text": self._raw_text,
        }
        self._send(payload)

    def _send(self, payload: dict):
        if self.channel == "stdout":
            print(json.dumps(payload, ensure_ascii=False), flush=True)
        elif callable(self.channel):
            self.channel(payload)
        # 그 외 채널은 무시 (잘못된 주입 방어)


class PickPlaceExecutor:
    """vision_data + command + bin_positions로 픽 앤 플레이스 실행."""

    def __init__(self, bin_positions: Optional[dict] = None,
                 status_emitter: Optional[StatusEmitter] = None):
        if bin_positions is None:
            try:
                bin_positions = load_bin_positions_from_firebase()
                print(f"📍 Firebase에서 bin_positions 로드: {list(bin_positions.keys())}")
            except Exception as e:
                print(f"⚠ Firebase 로드 실패 ({e}). 위쪽 _HARDCODED_BIN_POSITIONS 주석 해제 검토 필요.")
                bin_positions = {}
        self.bin_positions = bin_positions
        self.status = status_emitter or StatusEmitter()  # 기본 stdout

        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node("pick_place_dsr", namespace=ROBOT_ID)
        setattr(DR_init, "__dsr__node", self.node)
        from DSR_ROBOT2 import movel, wait, DR_MV_MOD_REL  # noqa: E402
        from DR_common2 import posx  # noqa: E402
        self._movel = movel
        self._wait = wait
        self._DR_MV_MOD_REL = DR_MV_MOD_REL
        self._posx = posx

        # DSR 서비스 클라이언트 안정화 대기
        for _ in range(10):
            rclpy.spin_once(self.node, timeout_sec=0.1)
        time.sleep(1.0)

    # ── 매핑 로직 ────────────────────────────────────────────────────────
    def _resolve_destination(self, obj: dict, command: dict) -> Optional[list]:
        """객체 1개 → 매칭되는 슬롯 좌표.

        너트/볼트: (color, shape, category)로 한국어 item 라벨을 만들어
                  Firebase prosess1의 정확 슬롯 좌표 직접 조회
                  (LLM의 destinations·primary_criteria는 무시 — 16종 슬롯 매핑이라 의미 없음)
        도구: LLM destinations["tool"]을 사용 (Firebase에 도구 슬롯이 따로 있으면 그 라벨로 조회)
        """
        category = obj.get("category")

        if category in ("nut", "bolt"):
            label = _build_item_label(obj.get("color"), obj.get("shape"), category)
            if not label:
                return None
            return self.bin_positions.get(label)

        if category == "tool":
            destinations = command.get("destinations") or {}
            bin_name = destinations.get("tool")
            if not bin_name:
                return None
            return self.bin_positions.get(bin_name)

        return None

    @staticmethod
    def _parse_exclude_entry(entry: str):
        """exclude entry 한 개 → (color, shape, category, name) 제약 튜플.
        각 슬롯은 None이면 '제약 없음(any)' 의미.

        지원 형식:
          - 단일 키워드:   "red", "square", "nut"  → 한 차원만 제약
          - 부분 조합:    "red_nut", "yellow_square", "red_square_nut"
                          → "_"로 쪼개 각 토큰을 색/모양/카테고리로 분류
          - 도구 이름:    "tool_<name>"  예: "tool_wrench" → cat=tool + name=wrench
        """
        if not entry:
            return (None, None, None, None)
        # 도구 이름 우선 처리
        if entry.startswith("tool_") and len(entry) > 5:
            return (None, None, "tool", entry[5:])

        color, shape, category = None, None, None
        for tok in entry.split("_"):
            if tok in _KNOWN_COLORS:
                color = tok
            elif tok in _KNOWN_SHAPES:
                shape = tok
            elif tok in _KNOWN_CATEGORIES:
                category = tok
            # 알 수 없는 토큰은 무시 (잘못된 라벨이면 아무것도 매칭 안 됨)
        return (color, shape, category, None)

    @classmethod
    def _matches_exclude(cls, obj: dict, exclude_list) -> bool:
        """객체 1개가 exclude 리스트의 어느 entry와 매칭되는지 검사.
        entry의 비어있지 않은 모든 제약(color/shape/category/name)이 obj와 일치하면 True.
        """
        if not exclude_list:
            return False
        obj_color = obj.get("color")
        obj_shape = obj.get("shape")
        obj_cat   = obj.get("category")
        obj_name  = obj.get("name")

        for entry in exclude_list:
            c, s, cat, name = cls._parse_exclude_entry(entry)
            # 빈 entry (제약 0개)는 매칭 안 함
            if c is None and s is None and cat is None and name is None:
                continue
            if c   is not None and obj_color != c:   continue
            if s   is not None and obj_shape != s:   continue
            if cat is not None and obj_cat   != cat: continue
            if name is not None and obj_name != name: continue
            return True
        return False

    def _filter_objects(self, vision_data: dict, command: dict):
        """targets 카테고리에 속하고 exclude에 해당하지 않는 객체만 yield."""
        targets = set(command.get("targets") or [])
        exclude = command.get("exclude") or []
        for obj in vision_data.get("objects", []):
            if obj.get("category") not in targets:
                continue
            if self._matches_exclude(obj, exclude):
                continue
            yield obj

    # ── 모션 (5단계 status emit 포함) ────────────────────────────────────
    def _pick_and_place(self, pick_pos: list, drop_pos: list,
                        target_id: Optional[str] = None, target_label: str = ""):
        """yolo_pract5 패턴: 픽 → -20mm → close → +20mm → drop+30mm → drop → open → ORIGIN.
        각 단계 전 Interface 3 status emit (moving/picking/placing).
        """
        # 1) moving — 픽업 위치로 이동
        self.status.emit("moving", f"{target_label} 픽업 위치로 이동", target_id)
        self._movel(self._posx(pick_pos), vel=VELOCITY, acc=ACC)

        # 2) picking — 하강 + 그리퍼 닫기 + 상승
        self.status.emit("picking", f"{target_label} 집는 중", target_id)
        self._movel(self._posx([0, 0, -20, 0, 0, 0]), vel=VELOCITY, acc=ACC, mod=self._DR_MV_MOD_REL)
        gm.gripper_close()
        self._wait(1)
        self._movel(self._posx([0, 0, 20, 0, 0, 0]), vel=VELOCITY, acc=ACC, mod=self._DR_MV_MOD_REL)

        # 3) moving — 드롭 위치로 이동 (+30mm 위 경유)
        self.status.emit("moving", f"{target_label} 드롭 위치로 이동", target_id)
        drop_high = drop_pos[:2] + [drop_pos[2] + 30] + drop_pos[3:]
        self._movel(self._posx(drop_high), vel=VELOCITY, acc=ACC)
        self._movel(self._posx(drop_pos), vel=VELOCITY, acc=ACC)

        # 4) placing — 그리퍼 열기
        self.status.emit("placing", f"{target_label} 슬롯에 놓는 중", target_id)
        gm.gripper_open()
        self._wait(1)

        # 5) moving — 원점 복귀
        self.status.emit("moving", "원점으로 복귀", target_id)
        self._movel(self._posx(ORIGIN_POS), vel=VELOCITY, acc=ACC)

    # ── action 분기 ─────────────────────────────────────────────────────
    def _execute_sort(self, vision_data: dict, command: dict):
        """sort: targets에 속하고 exclude에 없는 모든 객체를 자기 슬롯으로 이동."""
        objects = list(self._filter_objects(vision_data, command))
        raw_text = command.get("raw_text", "")
        self.status.begin_task(total=len(objects), raw_text=raw_text)

        if not objects:
            self.status.emit("idle", "처리할 객체 없음 — targets/exclude 필터 결과 0개")
            return

        print(f"🚀 sort 시작 — 대상 {len(objects)}개 (raw_text: {raw_text!r})")

        # 시작 — 원점 이동 + 그리퍼 초기 열기
        self.status.emit("moving", "원점으로 이동 (작업 시작)")
        self._movel(self._posx(ORIGIN_POS), vel=VELOCITY, acc=ACC)
        gm.gripper_open()

        for obj in objects:
            self.status.advance()  # task_progress.current += 1
            oid = obj["id"]
            color = obj.get("color")
            shape = obj.get("shape")
            cat   = obj.get("category")
            label = f"{color}_{shape}_{cat}" if color and shape else (obj.get("name") or oid)

            drop_pos = self._resolve_destination(obj, command)
            if drop_pos is None:
                self.status.emit("error", f"{label} 매칭 슬롯 없음 — 스킵", oid)
                continue

            c = obj["coordinates"]
            pick_pos = [c["x"], c["y"], c["z"]] + ORIGIN_POS[3:]
            self._pick_and_place(pick_pos, drop_pos, target_id=oid, target_label=label)

        # 종료
        self.status.emit("idle", "모든 작업 완료")
        print("🏁 sort 완료")

    # ── 외부 진입점 ──────────────────────────────────────────────────────
    def execute(self, vision_data: dict, command: dict):
        """Interface 2(LLM command)의 action에 따라 분기 실행.

        지원: sort, stop
        미지원(향후): prepare (작업 레시피 기반 세팅 — Stage 3)
        """
        action = command.get("action")
        raw_text = command.get("raw_text", "")
        # status emitter는 execute 전체에서 공유하므로 raw_text를 미리 보관
        self.status.begin_task(total=0, raw_text=raw_text)

        if action == "stop":
            self.status.emit("idle", "stop — 즉시 중단 신호 (실행 시작 전이라 동작 안 함)")
            return

        if action == "sort":
            self._execute_sort(vision_data, command)
            return

        self.status.emit(
            "error",
            f"미지원 action={action!r} — 현재 'sort'/'stop'만 처리. 'prepare' 등은 Stage 3 예정.")

    def shutdown(self):
        try:
            self.node.destroy_node()
        except Exception:
            pass


if __name__ == "__main__":
    # 테스트용 더미 (실 동작 시 vision_module + command_parser의 출력 dict 주입)
    dummy_vision = {
  "topic": "/vision/detected_objects",
  "timestamp": "2026-05-04T05:38:59Z",
  "total_count": 6,
  "objects": [
    {
      "id": "obj_001",
      "category": "nut",
      "color": "blue",
      "shape": "square",
      "coordinates": {
        "x": 359.1827523036246,
        "y": 98.98149677330473,
        "z": 256.5567756055126
      }
    },
    {
      "id": "obj_002",
      "category": "nut",
      "color": "green",
      "shape": "cross",
      "coordinates": {
        "x": 493.8867945853525,
        "y": -31.017258557359835,
        "z": 254.80533111029922
      }
    },
    {
      "id": "obj_003",
      "category": "nut",
      "color": "green",
      "shape": "square",
      "coordinates": {
        "x": 435.45125980302527,
        "y": 135.73127437940252,
        "z": 256.26399072015624
      }
    },
    {
      "id": "obj_004",
      "category": "nut",
      "color": "blue",
      "shape": "cross",
      "coordinates": {
        "x": 414.1566185577053,
        "y": 25.542317676421916,
        "z": 255.22559020130637
      }
    },
    {
      "id": "obj_005",
      "category": "nut",
      "color": "red",
      "shape": "square",
      "coordinates": {
        "x": 503.85514352255296,
        "y": 109.60017640593617,
        "z": 255.9303553063948
      }
    },
    {
      "id": "obj_006",
      "category": "nut",
      "color": "red",
      "shape": "hexagon",
      "coordinates": {
        "x": 327.2971462539919,
        "y": -29.64138508334665,
        "z": 251.5429638320665
      }
    }
  ]
}
    # ── command 실제 사용 필드 ──────────────────────────────────────
    #   action            : "sort" 또는 "stop" (그 외는 경고)
    #   targets           : 이 카테고리의 객체만 처리 (예: ["nut", "bolt"])
    #   exclude           : sort 대상에서 제외할 라벨/카테고리 (예: ["yellow_square_nut", "tool"])
    #   destinations.tool : 도구 슬롯 라벨 (도구 객체에만 사용)
    #   raw_text          : 진행 로그/Interface 3 emit에 사용
    # ── 무시되는 필드 (Interface 2 스펙 호환용으로만 둠) ─────────────
    #   primary_criteria, destinations.square/triangle/hexagon/cross/red/blue/...
    #   → 너트·볼트는 (color+shape+category)로 한국어 슬롯 라벨을 직접 만들어
    #     bin_positions에서 조회하므로 destinations 4박스 추상화는 사용 안 함
    dummy_command = {
        "topic": "/system/command",
        "command_id": "cmd_test",
        "raw_text": "노란 사각 너트 빼고 정리해줘",
        "action": "sort",
        "primary_criteria": "shape",   # informational only — Module 2 로직에선 미사용
        "targets": ["nut", "bolt"],    # 처리 대상 카테고리
        "exclude": ["yellow_square_nut"],  # 이 라벨에 해당하는 객체만 sort 제외
        "destinations": {
            # 너트/볼트는 아래 4개 키 무시됨 (16슬롯 매칭이라)
            "square": "box_A", "triangle": "box_B", "hexagon": "box_C", "cross": "box_D",
            # 도구일 때만 사용 (현재 모델은 도구 미감지)
            "tool": "toolbox_main",
        },
    }

    # status_emitter 기본값(stdout) 사용 — Interface 3 dict가 한 줄 JSON으로 출력됨.
    # 통합 시 ROS2 publisher로 교체:
    #     emitter = StatusEmitter(channel=lambda d: pub.publish(
    #         String(data=json.dumps(d, ensure_ascii=False))))
    #     executor = PickPlaceExecutor(status_emitter=emitter)
    executor = PickPlaceExecutor()
    try:
        executor.execute(dummy_vision, dummy_command)
    finally:
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
