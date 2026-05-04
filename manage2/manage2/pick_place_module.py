"""pick_place_module.py — Module 2: Vision 데이터 + LLM 명령 → 픽 앤 플레이스

입력:
    vision_data : Interface 1 dict — Vision 모듈이 출력하는 감지 결과
    command     : Interface 2 dict — LLM이 파싱한 사용자 명령
    bin_positions : {item_label: [x,y,z,a,b,c]} — Firebase prosess1 슬롯 좌표
        - 키 형식 (영문 코드):
            너트:  "<C>_<S>_N"  예: "R_R_N", "B_H_N"  (3색 × 3모양 = 9 슬롯)
            볼트:  "<C>_Z_B"   예: "R_Z_B"           (3색, 모양 무관 = 3 슬롯)
            도구:  "H"|"B"|"M"|"P"|"D"               (Hammer/Box-end/Monkey/Plier/Driver)
        - None이면 Firebase prosess1 동적 조회 (현재 활성 17 슬롯)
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
            exclude entry 형식 (사용자 친화적 풀네임 — Vision 출력과 동일):
              - 단일 키워드:   "red"/"square"/"nut" 등 (해당 차원 모두)
              - 부분 조합:    "red_nut", "yellow_square" 등
              - 풀 라벨:      "<color>_<shape>_<category>"  예: "yellow_square_nut"
              - 도구 카테고리: "tool" 또는 "tool_<name>" (예: "tool_hammer")
         b. 각 객체별 매핑 → Firebase 영문 코드 라벨로 변환:
              - 너트:  ('red','square','nut') → 'R_R_N'  → bin_positions 조회
              - 볼트:  ('red', any,   'bolt') → 'R_Z_B'  → bin_positions 조회 (모양 무관)
              - 도구:  obj.name             → 단일 문자 (예: 'hammer' → 'H')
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


# ── 라벨 매핑 (Firebase prosess1의 영문 코드 스키마) ──────────────────
# Vision 모듈은 영문 풀네임(red/square/nut), Firebase의 item 필드는 영문 단일 문자 코드.
#
# 너트:  <COLOR>_<SHAPE>_N   예: "R_R_N" (Red Square Nut), "B_H_N" (Blue Hexagon Nut)
# 볼트:  <COLOR>_Z_B         예: "R_Z_B" (모양 구분 없음, Z는 placeholder)
# 도구:  단일 문자          예: "H"(Hammer), "B"(Box-end wrench), "M"(Monkey wrench),
#                                "P"(Plier), "D"(Driver)
#
# 노랑 너트·볼트 슬롯, 삼각 너트 슬롯은 현재 Firebase에 없음 (정리통 12개 + 도구 5개만 운영).
_COLOR_CODE = {"red": "R", "blue": "B", "green": "G"}
_SHAPE_CODE = {"square": "R", "hexagon": "H", "cross": "C"}  # square→R(Rectangle)
# 너트는 N 카테고리, 볼트는 Z 위치자 + B 카테고리로 모양 구분 없이 색별 1슬롯

# 도구 이름 → Firebase 단일 문자 슬롯
# Vision 모듈이 obj.name으로 출력하는 영문 이름 기준 (모델 확장 시 정합 유지 필요)
_TOOL_CODE = {
    "hammer":   "H",
    "box_end":  "B",   # box-end wrench (스패너)
    "monkey":   "M",   # 몽키스패너
    "plier":    "P",
    "driver":   "D",
}

# exclude entry 파싱용 — 사용자 친화적 풀네임 기준
_KNOWN_COLORS     = set(_COLOR_CODE.keys())   # {"red","blue","green"}
_KNOWN_SHAPES     = set(_SHAPE_CODE.keys())   # {"square","hexagon","cross"}
_KNOWN_CATEGORIES = {"nut", "bolt", "tool"}


def _build_item_label(color: str, shape: str, category: str):
    """너트/볼트 → Firebase 영문 코드 라벨.
    너트:  ('red','square','nut')   → 'R_R_N'
    볼트:  ('red', any,    'bolt')  → 'R_Z_B'  (모양 무관, Z 고정)
    매핑 실패 시 None.
    """
    c = _COLOR_CODE.get(color)
    if not c:
        return None
    if category == "bolt":
        return f"{c}_Z_B"
    if category == "nut":
        s = _SHAPE_CODE.get(shape)
        if not s:
            return None
        return f"{c}_{s}_N"
    return None


def _build_tool_label(name: str):
    """도구 이름 → Firebase 단일 문자 슬롯 ('hammer' → 'H'). 매핑 실패 시 None."""
    if not name:
        return None
    return _TOOL_CODE.get(name)


# ── 하드코딩 fallback (Firebase 실패 시 활성화) — 현재 비활성 ────────────
# 2026-05-04 기준 prosess1 활성 슬롯 17개 스냅샷 (3색 × 4(볼트1+너트3) + 도구5).
# 활성화하려면 load_bin_positions_from_firebase의 except 블록에서 이 dict를 리턴.
# _HARDCODED_BIN_POSITIONS = {
#     # ── 정리통 (3색 × 4슬롯) — 1열 볼트, 2~4열 사각/육각/십자 너트 ──
#     "R_Z_B": [ 313.76,  -372.89,  323.73, 128.51, 175.19, 132.70],  # step0  빨강 볼트
#     "R_R_N": [ 313.76,  -435.84,  323.79, 128.51, 175.20, 132.70],  # step1  빨강 사각 너트
#     "R_H_N": [ 313.78,  -499.58,  323.78, 128.53, 175.19, 132.71],  # step2  빨강 육각 너트
#     "R_C_N": [ 313.73,  -561.92,  323.89, 128.55, 175.20, 132.73],  # step3  빨강 십자 너트
#     "B_Z_B": [ 225.52,  -374.68,  323.75, 128.51, 175.19, 132.70],  # step4  파랑 볼트
#     "B_R_N": [ 225.53,  -434.34,  323.74, 128.51, 175.19, 132.70],  # step5  파랑 사각 너트
#     "B_H_N": [ 225.55,  -505.03,  323.77, 128.52, 175.19, 132.71],  # step6  파랑 육각 너트
#     "B_C_N": [ 225.53,  -558.24,  323.75, 128.51, 175.19, 132.70],  # step7  파랑 십자 너트
#     "G_Z_B": [ 139.02,  -374.82,  323.75, 128.52, 175.19, 132.71],  # step8  초록 볼트
#     "G_R_N": [ 139.07,  -433.00,  323.74, 128.52, 175.19, 132.70],  # step9  초록 사각 너트
#     "G_H_N": [ 139.04,  -497.05,  323.76, 128.52, 175.19, 132.71],  # step10 초록 육각 너트
#     "G_C_N": [ 139.04,  -557.57,  323.76, 128.53, 175.19, 132.71],  # step11 초록 십자 너트
#     # ── 도구 5개 ─────────────────────────────────────────────────────
#     "H":     [ 199.91,  -204.12,  243.52, 134.79, 179.96, 132.07],  # step32 Hammer
#     "B":     [ 279.90,  -204.12,  243.51, 135.00, 179.96, 132.28],  # step33 Box-end wrench
#     "M":     [ 369.41,  -204.12,  243.51, 135.23, 179.96, 132.51],  # step34 Monkey wrench
#     "P":     [ 458.16,  -204.13,  243.52, 134.90, 179.96, 132.18],  # step35 Plier
#     "D":     [ 541.10,  -204.12,  243.52, 134.91, 179.96, 132.19],  # step36 Driver
# }


def load_bin_positions_from_firebase() -> dict:
    """Firebase prosess1의 모든 step을 item 라벨로 인덱싱한 dict 리턴.
    예: {"R_Z_B": [...], "R_R_N": [...], "B_R_N": [...], ..., "H": [...], "D": [...]}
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
        """객체 1개 → 매칭되는 Firebase 슬롯 좌표.

        너트:  (color, shape, 'nut')  → '<C>_<S>_N' (예: 'R_R_N') → bin_positions
        볼트:  (color, _,    'bolt')  → '<C>_Z_B'  (예: 'R_Z_B') — 모양 무관
        도구:  obj.name              → 단일 문자  (예: 'hammer' → 'H') → bin_positions
                (LLM destinations은 거치지 않음 — 도구마다 자기 슬롯이 정해져 있음)

        매핑 실패 또는 슬롯 미존재 시 None.
        """
        # command 인자는 현재 매핑에 직접 사용되지 않지만 후속 확장(레시피 등) 대비 유지
        del command

        category = obj.get("category")

        if category in ("nut", "bolt"):
            label = _build_item_label(obj.get("color"), obj.get("shape"), category)
            if not label:
                return None
            return self.bin_positions.get(label)

        if category == "tool":
            label = _build_tool_label(obj.get("name"))
            if not label:
                return None
            return self.bin_positions.get(label)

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
    # Module 1(vision_module) 출력 JSON을 그대로 복붙해도 동작하도록 json.loads 사용
    # (JSON의 null/true/false가 Python None/True/False로 자동 변환됨)
    dummy_vision = json.loads(r"""
{
  "topic": "/vision/detected_objects",
  "timestamp": "2026-05-04T09:41:45Z",
  "total_count": 5,
  "objects": [
    {
      "id": "obj_001",
      "category": "nut",
      "color": "blue",
      "shape": "cross",
      "coordinates": {
        "x": 430.2384326037544,
        "y": 131.3909729968585,
        "z": 252.81678055893286
      }
    },
    {
      "id": "obj_002",
      "category": "nut",
      "color": "green",
      "shape": "cross",
      "coordinates": {
        "x": 532.3964268292485,
        "y": 177.45109605345817,
        "z": 255.1814653727701
      }
    },
    {
      "id": "obj_003",
      "category": "nut",
      "color": "red",
      "shape": "hexagon",
      "coordinates": {
        "x": 324.2704393769013,
        "y": 115.9728649522318,
        "z": 255.5490268705123
      }
    },
    {
      "id": "obj_004",
      "category": "nut",
      "color": "red",
      "shape": "square",
      "coordinates": {
        "x": 378.58812076126367,
        "y": 223.07375936339406,
        "z": 255.39777181944612
      }
    },
    {
      "id": "obj_005",
      "category": "nut",
      "color": "blue",
      "shape": "square",
      "coordinates": {
        "x": 485.9438556510916,
        "y": 250.94030791670167,
        "z": 255.68368389662913
      }
    }
  ]
}
""")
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
    # command_parser 출력 JSON 그대로 복붙 (json.loads가 null → None 자동 변환)
    dummy_command = json.loads(r"""
{
  "topic": "/system/command",
  "command_id": "cmd_0bf8",
  "raw_text": "작업대 위에 너트 정리해줘.",
  "action": "sort",
  "primary_criteria": null,
  "targets": [
    "nut"
  ],
  "exclude": [],
  "destinations": null
}
""")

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
