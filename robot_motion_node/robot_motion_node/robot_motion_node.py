"""DooB-E unified motion node.

한 로봇 = 한 motion 노드. DSR M0609 모터 명령의 단일 owner.

토픽:
  - sub /robot/target_candidate  단발 pick (사용자 발화: "잡아"/"집어"/"들어"/"가져")
  - sub /robot/sort_task         배치 정리 (사용자 발화: "정리해줘"/"분류"/"치워")
  - pub /robot/status            INTERFACES.md §3 5-enum + phase + error 어휘 엄수

설계:
  pick 모드와 sort 모드는 공통 ``_execute_pick`` primitive를 공유:
      approach → pick_pose → close gripper → transit Z로 lift
  pick 모드는 lift 후 종료 (그리퍼에 객체 보유 — "들어줘" 의미).
  sort 모드는 lift 후 ``_deliver_to(drop_pose)`` 추가:
      drop_high → drop_pose → open gripper
  → "들어줘" = "정리해줘"의 부분집합.

저공비행 회피:
  pick 후 lift는 Firebase ``factory_operations/prosess2['복귀좌표'].z``
  절대 Z로 이동. 객체 높이·이전 위치와 무관하게 일정 transit 고도에서
  객체 간 transit하므로 키 큰 부품과의 충돌 회피.
  Firebase 미가용 시 ``ROBOT_MOTION_TRANSIT_Z_MM`` env, 그것도 없으면
  하드코딩 fallback.

상태 어휘 (INTERFACES.md §3 부록 A 매핑):
  approach_pose_ready  → moving / phase=approach_planned
  moving_approach      → moving / phase=approach_path
  approach_reached     → moving / phase=approach_reached
  picking              → picking
  picked               → idle  / phase=picked
  sort_item_ready      → moving / phase=item_ready
  sort_item_done       → task_progress.current 증가 (별도 state 없음)
  sorting              → moving / phase=sorting_loop
  placing              → placing
  target_pose_error    → error  / error.type=target_pose
"""
import json
import os
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from std_msgs.msg import String

from common.coord_transform import coordinates_to_mm, transform_camera_to_base, wrap_short_path_deg
from common.doobe_node import DoobENode
from common.object_selector import (
    COLOR_ALIASES,
    SHAPE_ALIASES,
    object_is_excluded,
    object_matches_selector,
    parse_selector,
)


# ---------------------------------------------------------------------------
# Environment & defaults
# ---------------------------------------------------------------------------

ROBOT_ID = os.environ.get("ROBOT_ID", "dsr01")
ROBOT_MODEL = os.environ.get("ROBOT_MODEL", "m0609")

DRY_RUN = os.environ.get("ROBOT_MOTION_DRY_RUN", "1").lower() not in {"0", "false", "no", "off"}
ENABLE_PICK = os.environ.get("ROBOT_ENABLE_PICK", "0").lower() in {"1", "true", "yes", "on"}
EXECUTE_SORT = os.environ.get("ROBOT_EXECUTE_SORT", "0").lower() in {"1", "true", "yes", "on"}

# pick (action) mode tunables
APPROACH_OFFSET_MM = float(os.environ.get("ROBOT_APPROACH_OFFSET_MM", "100.0"))
APPROACH_VELOCITY = float(os.environ.get("ROBOT_APPROACH_VEL", "20.0"))
APPROACH_ACCEL = float(os.environ.get("ROBOT_APPROACH_ACC", "20.0"))
PICK_Z_OFFSET_MM = float(os.environ.get("ROBOT_PICK_Z_OFFSET_MM", "-30.0"))
PICK_VELOCITY = float(os.environ.get("ROBOT_PICK_VEL", "10.0"))
PICK_ACCEL = float(os.environ.get("ROBOT_PICK_ACC", "10.0"))

# sort mode tunables — 2026-05-08 공격적 프로파일 (시연 임팩트). M0609 spec 근처.
# 환경변수로 override 가능. 너무 빠르면 ROBOT_SORT_VEL=60 식으로 낮추세요.
SORT_VELOCITY = float(os.environ.get("ROBOT_SORT_VEL", "90.0"))
SORT_ACCEL = float(os.environ.get("ROBOT_SORT_ACC", "90.0"))
SORT_PICK_VELOCITY = float(os.environ.get("ROBOT_SORT_PICK_VEL", "40.0"))
SORT_PICK_ACCEL = float(os.environ.get("ROBOT_SORT_PICK_ACC", "40.0"))
PICK_DESCEND_MM = float(os.environ.get("ROBOT_SORT_PICK_DESCEND_MM", "-20.0"))

# Pick Z 안전 하한 — depth 카메라 오인식으로 그리퍼가 작업대 표면을 짚어 외력감지(SAFE_STOP) 발동하는
# 케이스 방어망. ENABLED=1일 때 최종 pick z(robot base 좌표계)가 FLOOR_MM 미만으로 못 내려감.
# floor 값: 빈 그리퍼로 작업대 jaw 접지 z 실측 + 안전 마진 1mm. 2026-05-12 실측 241.63mm.
# ENABLED=0(default)이면 클램프 비활성 — 회귀 안전망.
PICK_Z_FLOOR_ENABLED = os.environ.get("ROBOT_PICK_Z_FLOOR_ENABLED", "0").lower() not in {"0", "false", "no", "off"}
PICK_Z_FLOOR_MM = float(os.environ.get("ROBOT_PICK_Z_FLOOR_MM", "241.63"))


# ===========================================================================
# Pick descend calibration — 객체 종류별 그리퍼 진입 깊이 (mm, 음수 = 하강)
# ===========================================================================
# 본 영역은 *캘리브레이션 데이터*입니다 (아키텍처 코드 아님).
# selector 문법은 ``common.object_selector.parse_selector``와 동일:
#   "bolt"             — 모든 볼트
#   "red_bolt"         — 빨간 볼트만 (color + category)
#   "yellow_square_nut" — 노랑 사각 너트만 (color + shape + category)
#   "tool_hammer"      — 망치만 (category + tool name)
#
# 우선순위:
#   1. env  ROBOT_SORT_PICK_DESCEND_MM_<selector>   (있으면 같은 label override)
#   2. DEFAULT_DESCEND_OVERRIDES (아래 리스트)
#   3. PICK_DESCEND_MM (selector 매칭 없을 때 글로벌 fallback)
#
# 매칭 우선순위: selector dict key 수 많을수록 먼저 매칭 (구체적일수록 우선).
# 새 calibration 검증 시 이 리스트에 한 줄 추가/수정만 하면 됨.
# ---------------------------------------------------------------------------
DEFAULT_DESCEND_OVERRIDES: List[Tuple[str, float]] = [
    # 2026-05-08 시연 검증값
    ("red_bolt",     -18.0),  # 빨간 볼트 — depth camera 빨간색 인식 편차 실측 캘리브
    ("bolt",         -30.0),  # 빨강 외 모든 볼트
    ("nut",          -17.0),  # 모든 너트
    ("tool_box_end", -15.0),  # 박스엔드만 더 얕게 (다른 도구보다 그립 깊이 깊음, 2026-05-08)
    ("tool",         -30.0),  # 박스엔드 외 모든 도구
]


def _build_descend_overrides() -> List[Tuple[Dict[str, str], float, str]]:
    """DEFAULT_DESCEND_OVERRIDES + env override 통합. label 단위로 env가 default
    덮어쓰기. 결과는 selector 구체성 내림차순.

    Returns ``[(selector_dict, mm, "<source>:<label>")]``.
    """
    # 1단계 — 하드코딩 baseline
    by_label: Dict[str, Tuple[float, str]] = {
        label: (mm, "hardcoded") for label, mm in DEFAULT_DESCEND_OVERRIDES
    }
    # 2단계 — env override
    prefix = "ROBOT_SORT_PICK_DESCEND_MM_"
    for key, value in os.environ.items():
        if not key.startswith(prefix):
            continue
        suffix = key[len(prefix):].lower()
        if not suffix:
            continue
        try:
            mm = float(value)
        except (TypeError, ValueError):
            continue
        by_label[suffix] = (mm, "env")
    # 3단계 — parse selector + 구체성 정렬
    overrides: List[Tuple[Dict[str, str], float, str]] = []
    for label, (mm, source) in by_label.items():
        sel = parse_selector(label)
        if sel:
            overrides.append((sel, mm, f"{source}:{label}"))
    overrides.sort(key=lambda x: -len(x[0]))
    return overrides


PICK_DESCEND_OVERRIDES = _build_descend_overrides()


def descend_mm_for(obj: Dict[str, Any]) -> Tuple[float, str]:
    """객체에 적용할 pick descend mm 결정. (값, 출처라벨)."""
    for sel, mm, source in PICK_DESCEND_OVERRIDES:
        if object_matches_selector(obj, sel):
            return mm, source
    return PICK_DESCEND_MM, "default"
DROP_APPROACH_MM = float(os.environ.get("ROBOT_SORT_DROP_APPROACH_MM", "30.0"))

# Sort orientation template (XYZABC). XYZ ignored (overwritten per object), ABC fixed.
ORIGIN_POS = [
    float(value)
    for value in os.environ.get("ROBOT_SORT_ORIGIN_POS", "459.99,-30.0,445.90,87.55,179.97,85.15").split(",")
]

# Transit Z fallback (when Firebase 복귀좌표 unavailable). 단위 mm.
# 2026-05-08 Firebase 라이브 확인 결과 복귀좌표.z = 425.07 — 그 값으로 sync.
TRANSIT_Z_FALLBACK_MM = float(os.environ.get("ROBOT_MOTION_TRANSIT_Z_MM", "425.07"))

# Home (기준좌표) fallback POSX — 작업 종료 후 복귀 자세. Firebase 미가용 시 사용.
# 2026-05-08 Firebase 라이브 확인 값 (XYZABC). 한인희 업로드 갱신 시 Firebase 우선.
HOME_POSX_FALLBACK = [367.64, 7.38, 425.07, 90.06, 179.97, 89.9]
# auto-return 비활성 토글 (디버깅·시연 옵션용).
RETURN_HOME_AFTER_TASK = os.environ.get("ROBOT_MOTION_RETURN_HOME", "1").lower() not in {"0", "false", "no", "off"}

# Deliver(공구 비치) 위치 산식 — 사용자 spec (2026-05-08):
#   y는 home.y로 고정, x가 점점 증가 (home.x + start_offset + i*spacing), z는 책상 위(=0).
#   기준좌표(home_posx)에서 +X 방향으로 일렬 정렬.
DELIVER_X_START_OFFSET_MM = float(os.environ.get("ROBOT_DELIVER_X_START_OFFSET_MM", "100.0"))
DELIVER_X_SPACING_MM = float(os.environ.get("ROBOT_DELIVER_X_SPACING_MM", "100.0"))
DELIVER_Z_MM = float(os.environ.get("ROBOT_DELIVER_Z_MM", "0.0"))

# Firebase config
BIN_POSITIONS_JSON = os.environ.get("ROBOT_BIN_POSITIONS_JSON", "")
_HERE = os.path.dirname(os.path.realpath(__file__))
FIREBASE_KEY_PATH = os.environ.get(
    "ROBOT_FIREBASE_KEY",
    os.path.join(_HERE, "serviceAccountKey.json"),
)
FIREBASE_DB_URL = os.environ.get(
    "ROBOT_FIREBASE_DB_URL",
    "https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app",
)

# Calibration (gripper-camera transform)
_DEFAULT_CALIB_PATH = os.path.abspath(
    os.path.join(_HERE, "..", "..", "calibration", "T_gripper2camera.npy")
)
GRIPPER_TO_CAMERA_PATH = os.environ.get("ROBOT_GRIPPER_TO_CAMERA", _DEFAULT_CALIB_PATH)

# Gripper hardware
GRIPPER_ENABLED = os.environ.get("ROBOT_GRIPPER_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
GRIPPER_NAME = os.environ.get("ROBOT_GRIPPER_NAME", "rg2")
TOOLCHARGER_IP = os.environ.get("ROBOT_TOOLCHARGER_IP", "192.168.1.1")
TOOLCHARGER_PORT = os.environ.get("ROBOT_TOOLCHARGER_PORT", "502")

# 그리퍼 파지 검증 (예외처리 #B): close 후 get_width 측정 → 임계 미만이면 미파지로 판정.
# 미파지 시 vision 새 frame 받아 같은 selector + 위치 근사 객체 매칭 → 새 좌표로 재시도.
# 한도 초과 또는 매칭 객체 없으면 sort skip / pick error.
GRIP_VERIFY_ENABLED = os.environ.get("ROBOT_GRIP_VERIFY_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
GRIP_MIN_WIDTH_MM = float(os.environ.get("ROBOT_GRIP_MIN_WIDTH_MM", "10.0"))
# 2회 재시도 — 1회는 일시 occlusion·timing에 약함. 2회로 안정성 ↑.
GRIP_RETRY_MAX = int(os.environ.get("ROBOT_GRIP_RETRY_MAX", "2"))
# 100mm 반경 — 떨어진 객체가 굴러간 거리 커버 (이전 60mm는 대부분 케이스 부족).
GRIP_RETRY_MATCH_RADIUS_MM = float(os.environ.get("ROBOT_GRIP_RETRY_MATCH_RADIUS_MM", "100.0"))
# vision fps=5 → 200ms 간격. 0.8s = 4프레임 보장 (이전 0.4s는 1프레임 불확실).
GRIP_RETRY_VISION_WAIT_SEC = float(os.environ.get("ROBOT_GRIP_RETRY_VISION_WAIT_SEC", "0.8"))
# retry recovery 자세 — True면 home_posx로 복귀 (그리퍼·팔이 객체 시야 가리지 않음 → vision 확보 ↑).
# False면 이전 동작 (현재 xy에서 transit_z만 lift). 1회 retry당 motion 시간 ↑하지만 매칭 성공률 ↑.
GRIP_RETRY_HOME_RECOVERY = os.environ.get("ROBOT_GRIP_RETRY_HOME_RECOVERY", "1").lower() not in {"0", "false", "no", "off"}
# close_gripper 비동기 — busy(bit 0)=0까지 polling. RG2 110mm/s ≈ full close ~1초.
GRIP_CLOSE_TIMEOUT_SEC = float(os.environ.get("ROBOT_GRIP_CLOSE_TIMEOUT_SEC", "2.0"))
GRIP_CLOSE_POLL_SEC = float(os.environ.get("ROBOT_GRIP_CLOSE_POLL_SEC", "0.05"))
# get_status() bit 1 = "internal- or external grip detected" (하드웨어 판정).
# True면 width 검증과 결합 — flag·width 모두 일관되어야 verified.
GRIP_USE_STATUS_FLAG = os.environ.get("ROBOT_GRIP_USE_STATUS_FLAG", "1").lower() not in {"0", "false", "no", "off"}

# Motion safety pause. 실물 시연 안정성을 위해 기본 OFF.
# true일 때만 /robot/safety hand_detected=True를 motion pause로 반영.
MOTION_SAFETY_ENABLED = os.environ.get("ROBOT_MOTION_SAFETY_ENABLED", "0").lower() not in {"0", "false", "no", "off"}

# Sort label mapping (verbatim from former sort_node)
COLOR_CODE = {"red": "R", "blue": "B", "green": "G"}
SHAPE_CODE = {"square": "R", "hexagon": "H", "cross": "C"}
TOOL_CODE = {
    "hammer": "H",
    "driver": "D",
    "plier": "P",
    "box_end": "B",
    "monkey": "M",
}

# UI 표시용 한국어 라벨. COLOR/SHAPE는 common ALIASES의 첫 번째 한글 별칭을 그대로 사용
# (canonical Korean form이 ALIASES에 이미 있어 single source of truth 유지).
def _first_korean(aliases):
    return next((a for a in aliases if not a.isascii()), aliases[0])


COLOR_KOR = {k: _first_korean(v) for k, v in COLOR_ALIASES.items()}
SHAPE_KOR = {k: _first_korean(v) for k, v in SHAPE_ALIASES.items()}
TOOL_KOR = {
    "hammer": "망치",
    "driver": "드라이버",
    "plier": "플라이어",
    "box_end": "박스엔드",
    "monkey": "멍키",
}


# ---------------------------------------------------------------------------
# DSR API loading
# ---------------------------------------------------------------------------

def load_dsr_api(node):
    """DSR_ROBOT2 import. Combined surface for pick + sort modes.

    rcylpy node must be created BEFORE this is called — DR_init binds to it.
    """
    try:
        import DR_init
        DR_init.__dsr__id = ROBOT_ID
        DR_init.__dsr__model = ROBOT_MODEL
        DR_init.__dsr__node = node
        from DSR_ROBOT2 import (
            DR_MV_MOD_REL,
            get_current_posx,
            get_current_posj,
            movel,
            movej,
            mwait,
        )
        from DR_common2 import posx, posj
        return {
            "DR_MV_MOD_REL": DR_MV_MOD_REL,
            "get_current_posx": get_current_posx,
            "get_current_posj": get_current_posj,
            "movel": movel,
            "movej": movej,
            "mwait": mwait,
            "posx": posx,
            "posj": posj,
        }, None
    except Exception as exc:
        return None, str(exc)


def load_gripper():
    if not GRIPPER_ENABLED:
        return None, "gripper disabled by ROBOT_GRIPPER_ENABLED"
    try:
        from robot_control.onrobot import RG
        return RG(GRIPPER_NAME, TOOLCHARGER_IP, TOOLCHARGER_PORT), None
    except Exception as exc:
        return None, str(exc)


# ---------------------------------------------------------------------------
# Firebase data loading (bin positions + transit Z from process2)
# ---------------------------------------------------------------------------

def load_bin_positions_from_json(path):
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    if isinstance(payload, dict) and "bin_positions" in payload:
        payload = payload["bin_positions"]
    if isinstance(payload, list):
        return {
            str(item["item"]): [item["x"], item["y"], item["z"], item["a"], item["b"], item["c"]]
            for item in payload
            if item and item.get("item")
        }
    if isinstance(payload, dict):
        return {
            str(key): value
            for key, value in payload.items()
            if isinstance(value, list) and len(value) >= 6
        }
    raise ValueError(f"unsupported bin json format: {path}")


def _ensure_firebase_app():
    """Idempotent firebase_admin init. Returns the db module."""
    import firebase_admin
    from firebase_admin import credentials, db
    if not Path(FIREBASE_KEY_PATH).exists():
        raise FileNotFoundError(FIREBASE_KEY_PATH)
    if not firebase_admin._apps:
        firebase_admin.initialize_app(
            credentials.Certificate(FIREBASE_KEY_PATH),
            {"databaseURL": FIREBASE_DB_URL},
        )
    return db


def load_bin_positions_from_firebase():
    db = _ensure_firebase_app()
    process = db.reference("factory_operations/prosess1").get()
    if isinstance(process, list):
        steps = [v for v in process if v is not None]
    elif isinstance(process, dict):
        steps = [v for k, v in sorted(process.items(), key=lambda x: int(x[0])) if v is not None]
    else:
        return {}
    return {
        step["item"]: [step["x"], step["y"], step["z"], step["a"], step["b"], step["c"]]
        for step in steps
        if step.get("item")
    }


def load_bin_positions_from_sql():
    """Load drop poses from PostgreSQL bin_positions table.

    Returns dict mapping item_label -> [x, y, z, a, b, c]. Raises on failure
    (empty table, DB unreachable, etc.). psycopg is imported lazily so this
    file keeps loading on machines without it installed.
    """
    import psycopg

    dsn = os.environ.get(
        "DOOBE_DB_URL", "postgresql://doobe:doobe_dev@127.0.0.1:5432/doobe"
    )
    with psycopg.connect(dsn, connect_timeout=5) as conn:
        with conn.cursor() as cur:
            cur.execute(
                "SELECT item_label, x, y, z, a, b, c FROM bin_positions ORDER BY item_label"
            )
            rows = cur.fetchall()
    if not rows:
        raise RuntimeError("bin_positions table is empty")
    return {row[0]: [float(v) for v in row[1:]] for row in rows}


def load_bin_positions():
    """Return ``(bin_positions, source)`` or raise.

    Priority: JSON env override → PostgreSQL → Firebase fallback.
    Firebase remains as a safety net (and is still used elsewhere by
    lookup_process2_row for reference coordinates).
    """
    if BIN_POSITIONS_JSON:
        return load_bin_positions_from_json(BIN_POSITIONS_JSON), f"json:{BIN_POSITIONS_JSON}"

    sql_error = None
    try:
        positions = load_bin_positions_from_sql()
        if positions:
            dsn = os.environ.get(
                "DOOBE_DB_URL", "postgresql://doobe:doobe_dev@127.0.0.1:5432/doobe"
            )
            return positions, f"sql:{dsn}"
        sql_error = "empty result"
    except Exception as exc:  # noqa: BLE001 — fall through to Firebase
        sql_error = f"{type(exc).__name__}: {exc}"

    print(
        f"[robot_motion_node] SQL bin_positions failed ({sql_error}); "
        f"falling back to Firebase",
        file=__import__("sys").stderr,
    )
    return load_bin_positions_from_firebase(), f"firebase:{FIREBASE_DB_URL} (fallback)"


def lookup_process2_row(row_name: str) -> Optional[Dict[str, Any]]:
    """Find row in ``factory_operations/prosess2`` whose ``item`` field equals
    ``row_name`` (prosess1과 동일 스키마). Return the row dict (with all fields:
    x, y, z, a, b, c, j1-j6, grip, vel, wait) or None.

    한인희가 process2에 reference 좌표(기준좌표·복귀좌표 등)를 올려둠.
    """
    try:
        db = _ensure_firebase_app()
        process2 = db.reference("factory_operations/prosess2").get()
        rows = []
        if isinstance(process2, list):
            rows = [v for v in process2 if v is not None]
        elif isinstance(process2, dict):
            rows = [v for k, v in sorted(process2.items(), key=lambda x: int(x[0])) if v is not None]
        for row in rows:
            if isinstance(row, dict) and row.get("item") == row_name:
                return row
    except Exception:
        return None
    return None


def row_to_posx(row: Dict[str, Any]) -> Optional[List[float]]:
    """Extract [x, y, z, a, b, c] from a process row dict. None on missing fields."""
    if not row:
        return None
    vals = [row.get(k) for k in ("x", "y", "z", "a", "b", "c")]
    if any(v is None for v in vals):
        return None
    try:
        return [float(v) for v in vals]
    except (TypeError, ValueError):
        return None


def row_to_posj(row: Dict[str, Any]) -> Optional[List[float]]:
    """Extract [j1..j6] from a process row dict. None on missing fields."""
    if not row:
        return None
    vals = [row.get(k) for k in ("j1", "j2", "j3", "j4", "j5", "j6")]
    if any(v is None for v in vals):
        return None
    try:
        return [float(v) for v in vals]
    except (TypeError, ValueError):
        return None


def load_transit_z() -> Tuple[float, str]:
    """복귀좌표.z 또는 fallback. (값, 출처)."""
    row = lookup_process2_row("복귀좌표")
    posx = row_to_posx(row) if row else None
    if posx:
        return posx[2], "firebase:process2['복귀좌표'].z"
    return TRANSIT_Z_FALLBACK_MM, f"fallback:{TRANSIT_Z_FALLBACK_MM}mm"


def load_home_posx() -> Tuple[List[float], str]:
    """기준좌표 row → POSX [x,y,z,a,b,c]. 작업 종료 후 복귀 위치.
    Firebase 미가용·row 없음 시 하드코딩 fallback."""
    row = lookup_process2_row("기준좌표")
    posx = row_to_posx(row) if row else None
    if posx:
        return posx, "firebase:process2['기준좌표']"
    return list(HOME_POSX_FALLBACK), "fallback (hardcoded)"


# ---------------------------------------------------------------------------
# Pose computation helpers
# ---------------------------------------------------------------------------

def make_approach_pose(base_coords: Dict[str, float], robot_pose: List[float]) -> List[float]:
    """object 직상부 100mm — pick mode 진입 포즈."""
    return [
        float(base_coords["x"]),
        float(base_coords["y"]),
        float(base_coords["z"]) + APPROACH_OFFSET_MM,
        float(robot_pose[3]),
        float(robot_pose[4]),
        float(robot_pose[5]),
    ]


def make_pick_descent_pose(base_coords: Dict[str, float], robot_pose: List[float]) -> List[float]:
    """pick 시 그리퍼가 접지하는 포즈 (object Z + offset, 보통 음수)."""
    return [
        float(base_coords["x"]),
        float(base_coords["y"]),
        float(base_coords["z"]) + PICK_Z_OFFSET_MM,
        float(robot_pose[3]),
        float(robot_pose[4]),
        float(robot_pose[5]),
    ]


def clamp_pose_z_to_floor(pose: List[float]) -> Tuple[List[float], bool, float]:
    """절대 pose의 z를 PICK_Z_FLOOR_MM으로 클램프.

    Returns ``(clamped_pose, fired, original_z)``:
      - ``clamped_pose``: z만 floor 위로 보정된 새 리스트 (입력 비파괴)
      - ``fired``: 클램프 발동 여부 (True면 z 변경됨)
      - ``original_z``: 클램프 전 z (로깅용)

    ENABLED=0이면 무조건 입력 그대로 반환.
    """
    original_z = float(pose[2])
    if not PICK_Z_FLOOR_ENABLED:
        return list(pose), False, original_z
    if original_z >= PICK_Z_FLOOR_MM:
        return list(pose), False, original_z
    clamped = list(pose)
    clamped[2] = PICK_Z_FLOOR_MM
    return clamped, True, original_z


def clamp_relative_descend(current_z: float, desired_relative_z: float) -> Tuple[float, bool, float]:
    """relative 하강량을 floor 기준으로 클램프.

    pre: ``current_z`` = 현재 robot pose z, ``desired_relative_z`` = 의도한 상대 하강(보통 음수).
    post: ``(clamped_relative, fired, would_be_z)``.
      - ``clamped_relative``: 실제로 보낼 상대 z (current_z + 이 값 >= floor 보장)
      - ``fired``: 클램프 발동 여부
      - ``would_be_z``: 클램프 전 도달 예정이었던 절대 z (로깅용)

    ENABLED=0이면 desired 그대로, fired=False.
    이미 current_z < floor면 추가 하강 0으로 clamp (방어).
    """
    would_be_z = current_z + desired_relative_z
    if not PICK_Z_FLOOR_ENABLED:
        return desired_relative_z, False, would_be_z
    if would_be_z >= PICK_Z_FLOOR_MM:
        return desired_relative_z, False, would_be_z
    clamped_relative = PICK_Z_FLOOR_MM - current_z
    if clamped_relative > 0.0:
        clamped_relative = 0.0
    return clamped_relative, True, would_be_z


def transit_lift_pose(
    current_pose: List[float],
    transit_z_mm: float,
    *,
    reset_c: Optional[float] = None,
) -> List[float]:
    """현재 XY/회전 유지, Z만 transit 고도로. 객체 들고 안전 transit 위해.

    reset_c가 주어지면 c값(yaw)을 그 값으로 강제 — 다음 sort cycle 진입 시
    J6를 기준좌표 자세로 reset해 누적 회전 차단용. 객체 보유 중 transit에는
    None(현재 자세 유지)이 안전.
    """
    c_value = reset_c if reset_c is not None else current_pose[5]
    return [
        float(current_pose[0]),
        float(current_pose[1]),
        float(transit_z_mm),
        float(current_pose[3]),
        float(current_pose[4]),
        float(c_value),
    ]


def make_drop_high(drop_pose: List[float]) -> List[float]:
    """drop 직전 hover 포즈 (drop Z + DROP_APPROACH_MM)."""
    return list(drop_pose[:2]) + [drop_pose[2] + DROP_APPROACH_MM] + list(drop_pose[3:])


def build_korean_label(obj: Dict[str, Any]) -> str:
    """UI 친화적 한국어 라벨 (예: '박스엔드', '빨간볼트', '초록육각너트').

    Firebase key(B/D/R_Z_B 등)는 build_item_label이 별도 담당.
    매핑 누락 시 영어 원문으로 graceful fallback (UI에 빈 문자열 안 보이도록).
    """
    category = obj.get("category")
    if category == "tool":
        name = str(obj.get("name") or "").lower()
        return TOOL_KOR.get(name, name or "도구")
    color = COLOR_KOR.get(str(obj.get("color") or "").lower(), "")
    if category == "bolt":
        return f"{color}볼트" if color else "볼트"
    if category == "nut":
        shape = SHAPE_KOR.get(str(obj.get("shape") or "").lower(), "")
        return f"{color}{shape}너트" if (color or shape) else "너트"
    return str(obj.get("name") or category or "물체")


def build_item_label(obj: Dict[str, Any]) -> Optional[str]:
    """Sort drop_pose lookup key.

    Firebase process1 키 컨벤션 (server.py SUNGYU_SHAPE_CODES와 일치):
      - 볼트: ``<color>_Z_B`` — Z는 "no shape" placeholder (볼트는 모양 없음)
      - 너트: ``<color>_<shape>_N`` — shape는 R/H/C (square/hexagon/cross)
      - 도구: ``<TOOL_CODE>`` — H/B/M/P/D
    """
    category = obj.get("category")
    if category == "bolt":
        color_code = COLOR_CODE.get(str(obj.get("color") or "").lower())
        if color_code:
            return f"{color_code}_Z_B"
    if category == "nut":
        color_code = COLOR_CODE.get(str(obj.get("color") or "").lower())
        shape_code = SHAPE_CODE.get(str(obj.get("shape") or "").lower())
        if color_code and shape_code:
            return f"{color_code}_{shape_code}_N"
    if category == "tool":
        return TOOL_CODE.get(str(obj.get("name") or "").lower())
    return None


# ---------------------------------------------------------------------------
# Status emission helpers (5-enum + phase + error)
# ---------------------------------------------------------------------------

VALID_STATES = {"idle", "moving", "picking", "placing", "error"}


# ---------------------------------------------------------------------------
# Node body
# ---------------------------------------------------------------------------

class RobotMotionNode(DoobENode):
    """단일 motion 노드. pick + sort 두 모드를 mutual-exclusion으로 처리."""

    def __init__(self):
        super().__init__("robot_motion_node", namespace=ROBOT_ID)

        # DSR / gripper
        self.dsr_api, self.dsr_error = load_dsr_api(self)
        self.gripper, self.gripper_error = load_gripper()

        # Sort destination data (Firebase or JSON)
        try:
            self.bin_positions, self.bin_source = load_bin_positions()
            self.bin_error = None
        except Exception as exc:
            self.bin_positions, self.bin_source, self.bin_error = {}, None, str(exc)

        # Transit Z for safe inter-object lift
        self.transit_z, self.transit_source = load_transit_z()

        # Home POSX (기준좌표) — 작업 종료 후 복귀 위치
        self.home_posx, self.home_source = load_home_posx()

        # Topics
        self.status_pub = self.create_publisher(String, "/robot/status", 10)
        self.create_subscription(String, "/robot/target_candidate", self.on_target_candidate, 10)
        self.create_subscription(String, "/robot/sort_task", self.on_sort_task, 10)
        # vision 캐시 — grip retry 시점에 새 frame 받아 같은 객체 재선택 위함.
        self.last_vision: Optional[Dict[str, Any]] = None
        self.create_json_subscription("/vision/detected_objects", self._on_vision)
        # 안전 일시정지 (예외처리 #A): MOTION_SAFETY_ENABLED일 때만
        # /robot/safety hand_detected=True를 다음 motion step 직전 wait로 반영.
        self.safety_paused: bool = False
        self.create_json_subscription("/robot/safety", self._on_safety)
        self.create_json_subscription("/system/safety_resume", self._on_safety_resume)

        # Queues + busy guard. Pick has lower priority than sort but FIFO between same kind.
        self.pending_candidates: List[Dict[str, Any]] = []
        self.pending_tasks: List[Dict[str, Any]] = []
        self.busy = False

        # Banner
        self.get_logger().info(
            f"robot_motion_node ready. DRY_RUN={DRY_RUN} ENABLE_PICK={ENABLE_PICK} "
            f"EXECUTE_SORT={EXECUTE_SORT}"
        )
        self.get_logger().info(f"Calibration: {GRIPPER_TO_CAMERA_PATH}")
        self.get_logger().info(f"Transit Z: {self.transit_z:.1f}mm  ({self.transit_source})")
        self.get_logger().info(
            f"Home POSX: [{', '.join(f'{v:.2f}' for v in self.home_posx)}]  ({self.home_source}) "
            f"return_home={RETURN_HOME_AFTER_TASK}"
        )
        if self.bin_positions:
            self.get_logger().info(
                f"Bin positions ({self.bin_source}): {list(self.bin_positions.keys())}"
            )
        # Pick descend 정책 (selector 기반 override + global fallback)
        self.get_logger().info(f"Pick descend default: {PICK_DESCEND_MM}mm")
        for sel, mm, label in PICK_DESCEND_OVERRIDES:
            self.get_logger().info(f"  override [{label}]: {mm}mm  selector={sel}")
        if self.dsr_error:
            self.get_logger().warn(f"DSR API unavailable: {self.dsr_error}")
        if self.gripper_error:
            self.get_logger().warn(f"Gripper unavailable: {self.gripper_error}")
        if self.bin_error:
            self.get_logger().warn(f"Bin positions unavailable (sort-mode disabled): {self.bin_error}")

    # ---- subscriptions -------------------------------------------------

    def on_target_candidate(self, msg):
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().error(f"Invalid target_candidate JSON: {exc}")
            return
        if self.busy:
            self.get_logger().warn(
                f"motion busy — dropping target_candidate id={payload.get('object_id')} "
                "(target_selector should not dispatch concurrent motion)"
            )
            return
        self.pending_candidates.append(payload)
        self.get_logger().info(f"queued pick candidate: {payload.get('object_id')}")

    def on_sort_task(self, msg):
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().error(f"Invalid sort_task JSON: {exc}")
            return
        if self.busy:
            self.get_logger().warn(
                f"motion busy — dropping sort_task command_id="
                f"{(payload.get('command') or {}).get('command_id')}"
            )
            return
        self.pending_tasks.append(payload)

    # ---- main spin tick ------------------------------------------------

    def process_next(self):
        """Called from main spin loop. Dispatches one queued item if free."""
        if self.busy:
            return
        # sort priority (배치 진행 중이라면 단발 pick은 후순위)
        if self.pending_tasks:
            task = self.pending_tasks.pop(0)
            self.busy = True
            try:
                self._dispatch_sort(task)
            finally:
                self.busy = False
            return
        if self.pending_candidates:
            candidate = self.pending_candidates.pop(0)
            self.busy = True
            try:
                self._dispatch_pick(candidate)
            finally:
                self.busy = False

    # ---- status emission (5-enum strict) -------------------------------

    def publish_status(
        self,
        state: str,
        *,
        phase: Optional[str] = None,
        error: Optional[Dict[str, Any]] = None,
        current_target_id: Optional[str] = None,
        message: str = "",
        raw_text: str = "",
        target: Optional[Dict[str, Any]] = None,
        target_pose_preview: Optional[Dict[str, Any]] = None,
        task_progress: Optional[Dict[str, int]] = None,
    ):
        if state not in VALID_STATES:
            self.get_logger().error(
                f"refusing to publish invalid state={state!r} (must be one of {VALID_STATES})"
            )
            return
        payload: Dict[str, Any] = {
            "topic": "/robot/status",
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "state": state,
            "current_target_id": current_target_id,
            "message": message,
            "raw_text": raw_text,
        }
        if phase is not None:
            payload["phase"] = phase
        if error is not None:
            payload["error"] = error
        if target is not None:
            payload["target"] = target
        if target_pose_preview is not None:
            payload["target_pose_preview"] = target_pose_preview
        if task_progress is not None:
            payload["task_progress"] = task_progress
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.status_pub.publish(msg)

    # ---- DSR motion primitives ----------------------------------------

    def _get_current_pose(self) -> List[float]:
        if not self.dsr_api:
            raise RuntimeError(self.dsr_error or "DSR API unavailable")
        return list(self.dsr_api["get_current_posx"]()[0])

    def _move_linear(self, pose, vel=None, acc=None, relative=False):
        if not self.dsr_api:
            raise RuntimeError(self.dsr_error or "DSR API unavailable")
        # 안전 정지 polling — 매 movel 직전 (예외처리 #A).
        self._wait_if_paused()
        posx = self.dsr_api["posx"]
        v = SORT_VELOCITY if vel is None else vel
        a = SORT_ACCEL if acc is None else acc
        if relative:
            self.dsr_api["movel"](posx(pose), vel=v, acc=a, mod=self.dsr_api["DR_MV_MOD_REL"])
        else:
            self.dsr_api["movel"](posx(pose), vel=v, acc=a)
        self.dsr_api["mwait"]()

    def _safe_move_to_pick_pose(self, pose, *, vel=None, acc=None, context: str = "") -> None:
        """절대 pick pose 이동 — PICK_Z_FLOOR_MM으로 z 클램프 후 _move_linear."""
        clamped, fired, orig_z = clamp_pose_z_to_floor(pose)
        if fired:
            self.get_logger().warn(
                f"pick z clamp (abs): {context} orig_z={orig_z:.2f} < floor={PICK_Z_FLOOR_MM:.2f} → using floor"
            )
        self._move_linear(clamped, vel=vel, acc=acc)

    def _safe_descend_relative(self, descend_mm: float, *, vel=None, acc=None, context: str = "") -> None:
        """relative 하강 — current_z + descend_mm이 floor 미만이면 클램프 후 _move_linear."""
        current = self._get_current_pose()
        clamped, fired, would_be = clamp_relative_descend(current[2], descend_mm)
        if fired:
            self.get_logger().warn(
                f"pick z clamp (rel): {context} would_be_z={would_be:.2f} < floor={PICK_Z_FLOOR_MM:.2f} "
                f"→ descend {descend_mm:.2f}→{clamped:.2f}mm"
            )
        self._move_linear([0, 0, clamped, 0, 0, 0], relative=True, vel=vel, acc=acc)

    def _close_gripper(self):
        if not self.gripper:
            raise RuntimeError(self.gripper_error or "gripper unavailable")
        self.gripper.close_gripper()
        self._wait_gripper_idle(GRIP_CLOSE_TIMEOUT_SEC, "close")

    def _open_gripper(self):
        if not self.gripper:
            raise RuntimeError(self.gripper_error or "gripper unavailable")
        self.gripper.open_gripper()
        self._wait_gripper_idle(GRIP_CLOSE_TIMEOUT_SEC, "open")

    def _wait_gripper_idle(self, timeout_sec: float, action: str) -> None:
        """그리퍼 motion 완료 polling — get_status() bit 0(busy)=0까지 대기.

        모션 명령(close/open/move)이 비동기 — 명령 즉시 return하므로 jaw 이동 중에
        width 측정하면 잘못된 값. busy=0될 때까지 polling 후 추가 settle 짧게.
        timeout 초과 시 안전상 그냥 진행 (이전 sleep-only 동작과 동일).
        """
        deadline = time.monotonic() + timeout_sec
        last_busy = None
        try:
            while time.monotonic() < deadline:
                status = self.gripper.get_status()
                busy = bool(status[0]) if status else False
                last_busy = busy
                if not busy:
                    time.sleep(0.05)                  # settle (modbus 읽기 직후 안정화)
                    return
                time.sleep(GRIP_CLOSE_POLL_SEC)
            self.get_logger().warn(
                f"gripper {action}: busy polling timeout ({timeout_sec:.1f}s, last_busy={last_busy})"
            )
        except Exception as exc:                       # noqa: BLE001
            # status 읽기 실패 시 fallback — 이전 동작(고정 sleep) 유지.
            self.get_logger().warn(f"gripper {action}: status polling 실패 ({exc}) — 0.8s sleep fallback")
            time.sleep(0.8)

    def _on_vision(self, payload: Dict[str, Any]) -> None:
        """vision frame 캐시. grip retry 시점에 새 frame 사용 위함."""
        self.last_vision = payload

    def _on_safety(self, payload: Dict[str, Any]) -> None:
        """/robot/safety 구독 — hand_detected=True면 다음 step 직전 wait 활성."""
        if not MOTION_SAFETY_ENABLED:
            if self.safety_paused:
                self.safety_paused = False
                self.get_logger().warn("safety pause CLEARED — ROBOT_MOTION_SAFETY_ENABLED=0")
            return
        new_paused = bool(payload.get("hand_detected"))
        if new_paused != self.safety_paused:
            self.safety_paused = new_paused
            self.get_logger().warn(
                f"safety pause {'ENABLED — 다음 motion step 직전 일시정지' if new_paused else 'CLEARED'}"
            )

    def _on_safety_resume(self, payload: Dict[str, Any]) -> None:
        """/system/safety_resume 구독 — paused 플래그 즉시 해제. paused 상태 wait loop 탈출."""
        self.safety_paused = False
        self.get_logger().info(
            f"safety resume received (source={payload.get('source', 'unknown')}) — 작업 재개"
        )

    def _wait_if_paused(self) -> None:
        """모든 motion step 직전에 호출. paused 플래그 True면 resume까지 spin loop.

        DSR API의 동기 blocking 특성상 step *내부* cancel은 못 함. step 사이에서만 멈춤.
        """
        if not MOTION_SAFETY_ENABLED or not self.safety_paused:
            return
        self.get_logger().warn("⏸ HAND 감지 — motion paused. resume 신호 대기 중...")
        while self.safety_paused and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info("▶ resume — 다음 step 진행")

    def _find_refreshed_object(self, obj: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        """vision 갱신본에서 같은 selector + 위치 근사 객체 찾기.

        매칭 기준: category 필수, color/shape/name은 obj에 있을 때만 비교.
        위치 근사: robot_base_coordinates 우선, 없으면 coordinates. radius 안에서 가장 가까운 것.

        매칭 실패 시 진단 dump — 후보 N개 중 어느 단계에서 탈락했는지 카운트 + selector
        통과한 후보의 가장 가까운 거리 출력. 다음 fix 방향(radius 늘릴지·매칭 완화할지) 판별용.
        """
        target_cat = obj.get("category")
        target_color = obj.get("color")
        target_shape = obj.get("shape")
        target_name = obj.get("name")
        selector_str = "/".join(str(v) for v in [target_color, target_cat, target_shape, target_name] if v)

        if not self.last_vision:
            self.get_logger().warn(f"grip retry 매칭: vision frame 없음 (selector={selector_str})")
            return None
        candidates = self.last_vision.get("objects") or []
        if not candidates:
            self.get_logger().warn(f"grip retry 매칭: vision 후보 0개 (selector={selector_str})")
            return None

        obj_coords = obj.get("robot_base_coordinates") or obj.get("coordinates") or {}
        obj_x, obj_y = obj_coords.get("x"), obj_coords.get("y")

        # 탈락 카운트 — 진단용
        miss = {"cat": 0, "color": 0, "shape": 0, "name": 0, "coord": 0, "out_of_radius": 0}
        nearest_selector_match_dist = float("inf")  # selector 통과 후보 중 가장 가까운 거리
        best, best_dist = None, float("inf")

        for cand in candidates:
            if cand.get("category") != target_cat:
                miss["cat"] += 1
                continue
            if target_color and cand.get("color") != target_color:
                miss["color"] += 1
                continue
            if target_shape and cand.get("shape") != target_shape:
                miss["shape"] += 1
                continue
            if target_name and cand.get("name") != target_name:
                miss["name"] += 1
                continue
            cc = cand.get("robot_base_coordinates") or cand.get("coordinates") or {}
            cx, cy = cc.get("x"), cc.get("y")
            if None in (cx, cy, obj_x, obj_y):
                miss["coord"] += 1
                continue
            try:
                dist = ((float(cx) - float(obj_x)) ** 2 + (float(cy) - float(obj_y)) ** 2) ** 0.5
            except (TypeError, ValueError):
                miss["coord"] += 1
                continue
            if dist < nearest_selector_match_dist:
                nearest_selector_match_dist = dist
            if dist < GRIP_RETRY_MATCH_RADIUS_MM and dist < best_dist:
                best, best_dist = cand, dist

        if best is not None:
            self.get_logger().info(
                f"grip retry 매칭 OK: {selector_str} dist={best_dist:.1f}mm (radius={GRIP_RETRY_MATCH_RADIUS_MM:.0f}mm)"
            )
            return best

        # 매칭 실패 dump — radius 초과한 selector 통과 후보가 있다면 거리 표시.
        radius_note = (
            f"closest_selector_match={nearest_selector_match_dist:.1f}mm (radius={GRIP_RETRY_MATCH_RADIUS_MM:.0f}mm 초과)"
            if nearest_selector_match_dist != float("inf")
            else "selector 통과 후보 0개 (모두 cat/color/shape/name 미일치)"
        )
        self.get_logger().warn(
            f"grip retry 매칭 실패: selector={selector_str} 후보={len(candidates)}개 "
            f"탈락[cat={miss['cat']} color={miss['color']} shape={miss['shape']} name={miss['name']} coord={miss['coord']}] "
            f"{radius_note}"
        )
        return None

    def _verify_grip(self, object_id: str = "") -> Tuple[bool, float]:
        """close 후 그리퍼 폭 측정해 객체가 잡혔는지 검증. (verified, width_mm).

        gripper 비활성·검증 비활성·측정 실패 시 안전상 True 반환 (파지 검증 통과 간주 →
        기존 흐름 그대로). 명시적 임계 미만일 때만 False 반환.
        """
        if not GRIP_VERIFY_ENABLED:
            return True, -1.0
        if not self.gripper:
            return True, -1.0
        try:
            width = float(self.gripper.get_width())
        except Exception as exc:                     # noqa: BLE001
            self.get_logger().warn(f"grip 측정 실패 (안전상 통과 간주): {exc}")
            return True, -1.0
        # width 검증 + RG 하드웨어 grip detected flag (bit 1) 결합.
        # 두 신호 모두 OK여야 verified — 한쪽만 OK인 경우 빈 그리퍼·물체 미파지 가능.
        width_ok = width > GRIP_MIN_WIDTH_MM
        flag_ok = True
        flag_str = "n/a"
        if GRIP_USE_STATUS_FLAG:
            try:
                status = self.gripper.get_status()
                flag_ok = bool(status[1]) if status and len(status) > 1 else False
                flag_str = "True" if flag_ok else "False"
            except Exception as exc:                  # noqa: BLE001
                # status 읽기 실패 시 width 단독으로 결정 (안전상 검증 진행).
                self.get_logger().warn(f"grip status 측정 실패 — width 단독 판정: {exc}")
                flag_ok = True
                flag_str = "err"
        verified = width_ok and flag_ok
        self.get_logger().info(
            f"grip verify: {object_id} width={width:.1f}mm threshold={GRIP_MIN_WIDTH_MM:.1f}mm "
            f"grip_flag={flag_str} → {'OK' if verified else 'FAIL (객체 미파지)'}"
        )
        return verified, width

    def _recover_for_retry(self, vel: float, acc: float) -> None:
        """grip retry 시 vision 확보용 회피 자세 이동 (그리퍼 open 포함).

        home_recovery=True (default): 그리퍼·팔이 객체 시야를 가리지 않도록 home_posx로
          안전 복귀 (transit_z 경유 저공비행 회피). vision 매칭 성공률 ↑.
        home_recovery=False: 이전 동작 — 현재 xy에서 transit_z만 lift (motion 짧음, 시야 가림 가능).
        """
        self._open_gripper()
        if not GRIP_RETRY_HOME_RECOVERY:
            current = self._get_current_pose()
            lift = transit_lift_pose(current, self.transit_z, reset_c=self.home_posx[5])
            self._move_linear(lift, vel=vel, acc=acc)
            return
        # home recovery: transit_z 경유 → home XY → home POSX (return_home과 동일 안전 패턴).
        current = self._get_current_pose()
        lift = transit_lift_pose(current, self.transit_z)
        self._move_linear(lift, vel=vel, acc=acc)
        home_at_transit = transit_lift_pose(self.home_posx, self.transit_z)
        self._move_linear(home_at_transit, vel=vel, acc=acc)
        self._move_linear(self.home_posx, vel=vel, acc=acc)

    # ---- Auto-return home (post-task standby) -------------------------

    def _return_to_home(self, *, raw_text: str = "", task_progress=None):
        """작업 종료 후 기준좌표(Home POSX)로 복귀. transit 고도 경유로 저공비행 회피.

        호출 전 그리퍼 상태는 호출자가 결정 (pick: 닫힌 상태로 복귀, sort: 열린 상태).
        DRY_RUN이거나 RETURN_HOME_AFTER_TASK=false면 skip.
        """
        if DRY_RUN or not RETURN_HOME_AFTER_TASK:
            return
        if not self.dsr_api:
            self.get_logger().warn("return_home: DSR API unavailable, skipping")
            return
        try:
            # phase=returning_home 알림
            self.publish_status(
                state="moving", phase="returning_home",
                message="기준좌표로 복귀 중입니다.",
                raw_text=raw_text,
                task_progress=task_progress,
            )
            # 1. 현재 위치에서 transit Z로 lift (안전 고도 확보)
            current = self._get_current_pose()
            lift_pose = transit_lift_pose(current, self.transit_z)
            self._move_linear(lift_pose, vel=SORT_VELOCITY, acc=SORT_ACCEL)
            # 2. transit 고도에서 home XY로 평면 이동
            home_at_transit = transit_lift_pose(self.home_posx, self.transit_z)
            self._move_linear(home_at_transit, vel=SORT_VELOCITY, acc=SORT_ACCEL)
            # 3. home POSX로 하강
            self._move_linear(self.home_posx, vel=SORT_VELOCITY, acc=SORT_ACCEL)
        except Exception as exc:
            self.get_logger().error(f"return_home 실패: {exc}")

    # ---- Single pick dispatch ("들어줘") -------------------------------

    def _dispatch_pick(self, candidate: Dict[str, Any]) -> None:
        object_id = candidate.get("object_id")
        raw_text = candidate.get("raw_text", "")
        korean_label = build_korean_label(candidate)
        try:
            base_coords, source = self._resolve_base_coords_from_candidate(candidate)
            robot_pose = self._get_current_pose()
            approach_pose = make_approach_pose(base_coords, robot_pose)
            pick_pose = make_pick_descent_pose(base_coords, robot_pose)
        except Exception as exc:
            self.get_logger().error(f"pick: target pose resolution failed: {exc}")
            self.publish_status(
                state="error",
                error={"type": "target_pose", "recoverable": False, "retry": 0},
                current_target_id=object_id,
                message=f"target pose 변환 실패: {exc}",
                raw_text=raw_text,
                task_progress={"current": 0, "total": 1},
            )
            return

        preview = {
            **candidate,
            "robot_pose": robot_pose,
            "robot_base_coordinates": base_coords,
            "robot_base_unit": "mm",
            "coordinate_source": source,
            "approach_pose": approach_pose,
            "approach_offset_mm": APPROACH_OFFSET_MM,
            "pick_pose": pick_pose,
            "pick_z_offset_mm": PICK_Z_OFFSET_MM,
            "transit_z_mm": self.transit_z,
            "enable_pick": ENABLE_PICK,
            "dry_run": DRY_RUN,
        }
        self.get_logger().info(
            f"pick: id={object_id} approach={approach_pose} pick={pick_pose} via={source}"
        )

        # phase=approach_planned (구 approach_pose_ready)
        self.publish_status(
            state="moving", phase="approach_planned",
            current_target_id=object_id,
            message=f"{korean_label} approach pose 준비 완료. DRY_RUN={DRY_RUN}",
            raw_text=raw_text, target=candidate, target_pose_preview=preview,
            task_progress={"current": 0, "total": 1},
        )

        if DRY_RUN:
            self.get_logger().info("DRY_RUN: pick motion skipped.")
            return

        # phase=approach_path
        self.publish_status(
            state="moving", phase="approach_path",
            current_target_id=object_id,
            message=f"{korean_label}을(를) approach pose로 저속 이동 중입니다.",
            raw_text=raw_text, target=candidate, target_pose_preview=preview,
            task_progress={"current": 0, "total": 1},
        )
        self._move_linear(approach_pose, vel=APPROACH_VELOCITY, acc=APPROACH_ACCEL)

        # phase=approach_reached
        self.publish_status(
            state="moving", phase="approach_reached",
            current_target_id=object_id,
            message=f"{korean_label} approach pose 도착.",
            raw_text=raw_text, target=candidate, target_pose_preview=preview,
            task_progress={"current": 1, "total": 1},
        )

        if not ENABLE_PICK:
            self.get_logger().info("ENABLE_PICK=false: stopping at approach pose.")
            return

        # state=picking — 그리퍼 닫는 중
        self.publish_status(
            state="picking",
            current_target_id=object_id,
            message=f"{korean_label}을(를) pick pose로 내려가 그리퍼를 닫습니다.",
            raw_text=raw_text, target=candidate, target_pose_preview=preview,
            task_progress={"current": 1, "total": 1},
        )
        try:
            self._safe_move_to_pick_pose(
                pick_pose, vel=PICK_VELOCITY, acc=PICK_ACCEL,
                context=f"pick id={object_id}",
            )
            self._close_gripper()
            verified, grip_width = self._verify_grip(object_id)
            # 파지 실패 시 vision 새 frame으로 재선택 후 재시도.
            retry_count = 0
            while not verified and retry_count < GRIP_RETRY_MAX:
                retry_count += 1
                # 그리퍼 open + 회피 자세 (default home_posx) — 시야 가림 회피.
                self._recover_for_retry(vel=PICK_VELOCITY, acc=PICK_ACCEL)
                time.sleep(GRIP_RETRY_VISION_WAIT_SEC)
                refreshed = self._find_refreshed_object(candidate)
                if refreshed is None:
                    self.get_logger().warn(f"pick retry {retry_count}: vision 매칭 객체 없음")
                    break
                try:
                    new_base, src = self._resolve_base_coords_from_candidate(refreshed)
                except Exception as exc:                     # noqa: BLE001
                    self.get_logger().warn(f"pick retry {retry_count}: base 변환 실패 ({exc})")
                    break
                pick_pose = make_pick_descent_pose(new_base, robot_pose)
                self.publish_status(
                    state="moving", phase="approach_path",
                    current_target_id=object_id,
                    message=f"{korean_label} 재접근 중 ({retry_count}/{GRIP_RETRY_MAX})",
                    raw_text=raw_text, target=refreshed, target_pose_preview=preview,
                    task_progress={"current": 1, "total": 1},
                )
                self._safe_move_to_pick_pose(
                    pick_pose, vel=PICK_VELOCITY, acc=PICK_ACCEL,
                    context=f"pick retry id={object_id} attempt={retry_count}",
                )
                self._close_gripper()
                verified, grip_width = self._verify_grip(object_id)
            if not verified:
                self._open_gripper()
                current = self._get_current_pose()
                lift_pose = transit_lift_pose(current, self.transit_z)
                self._move_linear(lift_pose, vel=PICK_VELOCITY, acc=PICK_ACCEL)
                self.publish_status(
                    state="error",
                    error={"type": "grip_failed", "recoverable": True, "retry": retry_count},
                    current_target_id=object_id,
                    message=f"{korean_label} 파지 실패 ({retry_count}회 재시도, width={grip_width:.1f}mm). 다시 시도해주세요.",
                    raw_text=raw_text, target=candidate, target_pose_preview=preview,
                    task_progress={"current": 1, "total": 1},
                )
                return
            # 안전 transit 고도로 lift — 객체 위 100mm가 아니라 절대 transit_z
            current = self._get_current_pose()
            lift_pose = transit_lift_pose(current, self.transit_z)
            self._move_linear(lift_pose, vel=PICK_VELOCITY, acc=PICK_ACCEL)
        except Exception as exc:
            self.get_logger().error(f"pick: motion failed at picking stage: {exc}")
            self.publish_status(
                state="error",
                error={"type": "internal", "recoverable": False, "retry": 0},
                current_target_id=object_id,
                message=f"pick 실패: {exc}",
                raw_text=raw_text, target=candidate, target_pose_preview=preview,
                task_progress={"current": 1, "total": 1},
            )
            return

        # 작업 종료 후 기준좌표로 복귀 (그리퍼는 닫힌 상태로 유지 — 객체 보유)
        self._return_to_home(
            raw_text=raw_text,
            task_progress={"current": 1, "total": 1},
        )

        # 단발 pick 최종 — phase=picked, state=idle (그리퍼 객체 보유 + 기준좌표 도착)
        self.publish_status(
            state="idle", phase="picked",
            current_target_id=object_id,
            message=f"{korean_label} 집기 동작 완료. 기준좌표에서 대기 중입니다.",
            raw_text=raw_text, target=candidate, target_pose_preview=preview,
            task_progress={"current": 1, "total": 1},
        )

    def _resolve_base_coords_from_candidate(self, candidate):
        """Resolve target coords in robot base frame (mm). Prefer pre-computed
        ``robot_base_coordinates`` from target_selector, else camera→base via
        calibration."""
        robot_base = candidate.get("robot_base_coordinates")
        camera_coords = candidate.get("camera_coordinates")
        camera_unit = candidate.get("camera_unit") or candidate.get("coordinate_unit") or "mm"
        robot_base_unit = candidate.get("robot_base_unit") or candidate.get("coordinate_unit") or "mm"
        if robot_base:
            return coordinates_to_mm(robot_base, robot_base_unit), "robot_base_coordinates"
        if not camera_coords:
            raise ValueError("target candidate has no camera_coordinates or robot_base_coordinates")
        if not os.path.exists(GRIPPER_TO_CAMERA_PATH):
            raise FileNotFoundError(GRIPPER_TO_CAMERA_PATH)
        robot_pose = self._get_current_pose()
        base = transform_camera_to_base(camera_coords, robot_pose, GRIPPER_TO_CAMERA_PATH, camera_unit)
        return base, "camera_coordinates"

    # ---- Sort dispatch ("정리해줘") ------------------------------------

    def _dispatch_sort(self, task: Dict[str, Any]) -> None:
        command = task.get("command") or {}
        raw_text = command.get("raw_text", "")

        if command.get("action") == "stop":
            try:
                self._return_to_home(raw_text=raw_text)
            except Exception as exc:                     # noqa: BLE001
                self.get_logger().warn(f"stop 후 기준좌표 복귀 실패: {exc}")
            self.publish_status(
                state="idle",
                message="정지 명령을 받았습니다. 기준좌표에서 대기 중입니다.",
                raw_text=raw_text,
                task_progress={"current": 0, "total": 0},
            )
            return

        is_deliver = command.get("action") == "deliver"

        # sort 모드는 Firebase 정리통 좌표 필수. deliver는 사용 안 함.
        if not is_deliver and self.bin_error:
            self.get_logger().error(f"sort: bin positions unavailable: {self.bin_error}")
            self.publish_status(
                state="error",
                error={"type": "internal", "recoverable": False, "retry": 0},
                message=f"정리통 좌표 로드 실패: {self.bin_error}",
                raw_text=raw_text,
                task_progress={"current": 0, "total": 0},
            )
            return

        plan, errors = (
            self._resolve_deliver_plan(task) if is_deliver
            else self._resolve_sort_plan(task)
        )
        for obj, reason in errors:
            self.get_logger().warn(f"Skipping {obj.get('id')}: {reason}")
        total = len(plan)

        # 시작 — phase=sorting_loop (구 sorting)
        action_label = "비치 작업" if is_deliver else "정리 작업"
        self.publish_status(
            state="moving", phase="sorting_loop",
            message=f"{action_label} 시작: 대상 {total}개",
            raw_text=raw_text,
            task_progress={"current": 0, "total": total},
        )

        for idx, item in enumerate(plan, start=1):
            try:
                self._execute_sort_item(item, idx, total, raw_text)
            except Exception as exc:
                obj = item["object"]
                self.get_logger().error(f"sort item {obj.get('id')} failed: {exc}")
                self.publish_status(
                    state="error",
                    error={"type": "internal", "recoverable": True, "retry": 0},
                    current_target_id=obj.get("id"),
                    message=f"항목 처리 실패: {exc}",
                    raw_text=raw_text,
                    task_progress={"current": idx - 1, "total": total},
                )
                return

        # 모든 항목 처리 후 기준좌표로 복귀 (그리퍼는 마지막 placing에서 이미 열린 상태)
        self._return_to_home(
            raw_text=raw_text,
            task_progress={"current": total, "total": total},
        )

        # 최종 idle + task_progress.current=total (기준좌표 도착)
        self.publish_status(
            state="idle",
            message=f"{action_label} 완료: {total}개. 기준좌표에서 대기 중입니다.",
            raw_text=raw_text,
            task_progress={"current": total, "total": total},
        )

    def _resolve_sort_plan(self, task) -> Tuple[List[Dict[str, Any]], List[Tuple[Dict[str, Any], str]]]:
        command = task.get("command") or {}
        vision = task.get("vision") or {}
        objects = self._filter_sort_objects(vision, command)
        self.get_logger().info(
            f"[sort] command={command.get('command_id')} targets={command.get('targets')} "
            f"-> {len(objects)} objects"
        )
        plan: List[Dict[str, Any]] = []
        errors: List[Tuple[Dict[str, Any], str]] = []
        for obj in objects:
            item_label = build_item_label(obj)
            drop_pose = self.bin_positions.get(item_label) if item_label else None
            if not item_label:
                errors.append((obj, "label_mapping_failed"))
                continue
            if not drop_pose:
                errors.append((obj, f"bin_not_found:{item_label}"))
                continue
            try:
                base_coords, source = self._resolve_base_coords_from_obj(obj)
            except Exception as exc:
                errors.append((obj, f"base_transform_failed:{exc}"))
                continue
            yaw_offset_val = 0.0
            try:
                yaw = obj.get("grasp_yaw_offset_deg")
                if yaw is not None:
                    yaw_offset_val = float(yaw)
            except (TypeError, ValueError):
                pass
            pick_rz = ORIGIN_POS[5] + yaw_offset_val
            pick_pose = [
                base_coords["x"], base_coords["y"], base_coords["z"],
                ORIGIN_POS[3], ORIGIN_POS[4], pick_rz,
            ]
            plan.append({
                "object": obj,
                "item_label": item_label,
                "coordinate_source": source,
                "pick_pose": pick_pose,
                "drop_pose": [float(v) for v in drop_pose[:6]],
                "grasp_yaw_offset_deg": yaw_offset_val,
            })
        return plan, errors

    def _resolve_deliver_plan(self, task) -> Tuple[List[Dict[str, Any]], List[Tuple[Dict[str, Any], str]]]:
        """공구 비치 plan — Firebase bin lookup 대신 home_posx 기반 동적 좌표 계산.

        N개 도구를 home.x + start_offset + i*spacing 위치에 X축 일렬 정렬.
        y는 home.y 고정, z는 책상 위(=0).
        """
        command = task.get("command") or {}
        vision = task.get("vision") or {}
        # sort_payload가 이미 tool_names로 필터링했으므로 vision.objects는 비치 대상만 포함
        objects = list(vision.get("objects") or [])
        self.get_logger().info(
            f"[deliver] command={command.get('command_id')} "
            f"tool_names={command.get('tool_names')} -> {len(objects)} objects"
        )
        plan: List[Dict[str, Any]] = []
        errors: List[Tuple[Dict[str, Any], str]] = []
        home_x, home_y = self.home_posx[0], self.home_posx[1]
        for i, obj in enumerate(objects):
            try:
                base_coords, source = self._resolve_base_coords_from_obj(obj)
            except Exception as exc:
                errors.append((obj, f"base_transform_failed:{exc}"))
                continue
            yaw_offset_val = 0.0
            try:
                yaw = obj.get("grasp_yaw_offset_deg")
                if yaw is not None:
                    yaw_offset_val = float(yaw)
            except (TypeError, ValueError):
                pass
            pick_rz = ORIGIN_POS[5] + yaw_offset_val
            pick_pose = [
                base_coords["x"], base_coords["y"], base_coords["z"],
                ORIGIN_POS[3], ORIGIN_POS[4], pick_rz,
            ]
            # Deliver 위치: i번째 = home.x + start_offset + i*spacing, y=home.y, z=DELIVER_Z
            deliver_x = home_x + DELIVER_X_START_OFFSET_MM + i * DELIVER_X_SPACING_MM
            drop_pose = [
                deliver_x, home_y, DELIVER_Z_MM,
                ORIGIN_POS[3], ORIGIN_POS[4], ORIGIN_POS[5],
            ]
            plan.append({
                "object": obj,
                "item_label": f"deliver_{i+1}",
                "coordinate_source": source,
                "pick_pose": pick_pose,
                "drop_pose": drop_pose,
                "grasp_yaw_offset_deg": yaw_offset_val,
            })
        return plan, errors

    def _filter_sort_objects(self, vision, command):
        """targets / exclude 적용. (verbatim from sort_node behaviour)"""
        objs = vision.get("objects") or []
        targets = command.get("targets") or []
        target_sels = [parse_selector(t) for t in targets]
        target_sels = [s for s in target_sels if s]
        out = []
        for obj in objs:
            if target_sels and not any(object_matches_selector(obj, s) for s in target_sels):
                continue
            if object_is_excluded(obj, command.get("exclude")):
                continue
            out.append(obj)
        return out

    def _resolve_base_coords_from_obj(self, obj):
        """비전 객체 dict에서 base 좌표 도출. coordinate_frame 인지."""
        rb = obj.get("robot_base_coordinates")
        unit = obj.get("robot_base_unit") or obj.get("coordinate_unit") or "mm"
        if rb:
            return coordinates_to_mm(rb, unit), "robot_base_coordinates"
        cam = obj.get("coordinates") or obj.get("camera_coordinates")
        cam_unit = obj.get("coordinate_unit") or "mm"
        if not cam:
            raise ValueError("object has no coordinates")
        if not os.path.exists(GRIPPER_TO_CAMERA_PATH):
            raise FileNotFoundError(GRIPPER_TO_CAMERA_PATH)
        robot_pose = self._get_current_pose()
        return transform_camera_to_base(cam, robot_pose, GRIPPER_TO_CAMERA_PATH, cam_unit), "camera_coordinates"

    @staticmethod
    def _resolve_drop_rz(obj: Dict[str, Any], original_drop_rz: float) -> Tuple[float, str]:
        """도구 drop 시 사용할 wrist yaw 결정 — 사용자 spec.

        spec: 도구 머리(tip)의 base frame Y 방향으로 결정.
          머리 +Y → flip 0   (슬롯 c값 그대로)
          머리 -Y → flip 180 (슬롯 c값 + 180°)

        우선순위:
          1. base-frame flip (target_selector가 dy 부호로 산출)
          2. image-frame fallback (3D 실패 시 image_orientation_deg vs grasp_yaw 비교)
          3. 슬롯 c값 그대로 (keypoint 자체가 없을 때)

        Pick은 OBB grasp_yaw_offset 그대로 (변경 없음).
        """
        if obj.get("category") != "tool":
            return float(original_drop_rz), "slot"

        # 1순위 — base-frame binary flip
        flip = obj.get("drop_rz_flip_deg")
        if flip is not None:
            try:
                preview = obj.get("target_pose_preview") or {}
                kp_base = preview.get("keypoint_base_direction") or {}
                dy = kp_base.get("dy_base")
                dy_str = f" dy_base={dy:+.1f}mm" if isinstance(dy, (int, float)) else ""
                return (
                    (float(original_drop_rz) + float(flip)) % 360.0,
                    f"keypoint-base flip={float(flip):.0f}°{dy_str}",
                )
            except (TypeError, ValueError):
                pass

        # 2순위 — 픽셀 직접 비교 (단순 & 안정).
        # UI 화살표 그대로: end_pixel.y - start_pixel.y 부호. 3D 변환·각도 산수 모두 우회.
        # 폴라리티 (image y vs base y mapping)는 카메라 마운트마다 다를 수 있어
        # ROBOT_KEYPOINT_PIXEL_FLIP_INVERT=1 로 인버트 가능.
        kp_dir = obj.get("keypoint_direction") or {}
        sp = kp_dir.get("start_pixel") or {}
        ep = kp_dir.get("end_pixel") or {}
        sy, ey = sp.get("y"), ep.get("y")
        if sy is not None and ey is not None:
            try:
                dy_pixel = float(ey) - float(sy)   # +면 image에서 tip이 아래쪽
                flip_img = 180.0 if dy_pixel > 0 else 0.0
                if os.environ.get("ROBOT_KEYPOINT_PIXEL_FLIP_INVERT", "0").lower() in {"1", "true", "yes", "on"}:
                    flip_img = 180.0 - flip_img   # 0↔180
                preview = obj.get("target_pose_preview") or {}
                base_err = preview.get("keypoint_base_error") or "no start/end_camera"
                return (
                    (float(original_drop_rz) + flip_img) % 360.0,
                    f"pixel flip={flip_img:.0f}° dy_pixel={dy_pixel:+.1f}px (base 실패: {base_err})",
                )
            except (TypeError, ValueError):
                pass

        # 3순위 — slot c값 그대로
        preview = obj.get("target_pose_preview") or {}
        base_err = preview.get("keypoint_base_error")
        if base_err:
            return float(original_drop_rz), f"slot (base 실패 + image fallback도 불가: {base_err})"
        return float(original_drop_rz), "slot (keypoint 정보 없음)"

    def _execute_sort_item(self, item, index, total, raw_text):
        obj = item["object"]
        object_id = obj.get("id")
        item_label = item["item_label"]
        korean_label = build_korean_label(obj)
        pick_pose = item["pick_pose"]
        drop_pose = list(item["drop_pose"])  # copy — drop rz 보정 시 변경 가능
        completed = index - 1
        category = obj.get("category")
        descend_mm, descend_source = descend_mm_for(obj)
        grasp_source = "keypoint" if obj.get("grasp_coordinates") else "bbox_center"

        new_drop_rz, drop_rz_source = self._resolve_drop_rz(obj, drop_pose[5])
        # tool head/tail flip can choose +180° instead of -180°; force shortest J6 path.
        if obj.get("category") == "tool":
            try:
                current_c = self._get_current_pose()[5]
            except Exception as exc:                     # noqa: BLE001
                self.get_logger().warn(f"current pose 조회 실패, drop_rz wrap skip: {exc}")
            else:
                new_drop_rz = wrap_short_path_deg(new_drop_rz, current_c)
        drop_pose[5] = new_drop_rz
        drop_high = make_drop_high(drop_pose)

        preview = {
            "item_label": item_label,
            "coordinate_source": item.get("coordinate_source"),
            "pick_pose": pick_pose,
            "drop_pose": drop_pose,
            "drop_approach_pose": drop_high,
            "drop_rz_source": drop_rz_source,
            "pick_descend_mm": descend_mm,
            "transit_z_mm": self.transit_z,
            "travel_vel": SORT_VELOCITY,
            "travel_acc": SORT_ACCEL,
            "pick_vel": SORT_PICK_VELOCITY,
            "pick_acc": SORT_PICK_ACCEL,
            "dry_run": DRY_RUN,
            "execute_sort": EXECUTE_SORT,
        }

        # phase=item_ready (구 sort_item_ready)
        self.publish_status(
            state="moving", phase="item_ready",
            current_target_id=object_id,
            message=f"{korean_label} 정리 pose 준비 완료",
            raw_text=raw_text, target=obj, target_pose_preview=preview,
            task_progress={"current": completed, "total": total},
        )
        self.get_logger().info(
            f"sort {index}/{total}: {object_id} {item_label} cat={category} "
            f"grasp={grasp_source} "
            f"descend={descend_mm}mm ({descend_source}) drop_rz={drop_pose[5]:.2f}° ({drop_rz_source})"
        )

        if DRY_RUN or not EXECUTE_SORT:
            self.get_logger().info(
                f"sort dry-run (DRY_RUN={DRY_RUN} EXECUTE_SORT={EXECUTE_SORT}): "
                f"motion skipped for {object_id}"
            )
            # task_progress.current 증가만 (구 sort_item_done)
            self.publish_status(
                state="moving", phase="item_done",
                current_target_id=object_id,
                message=f"{korean_label} (dry) 처리 완료",
                raw_text=raw_text, target=obj, target_pose_preview=preview,
                task_progress={"current": index, "total": total},
            )
            return

        # 매 sort cycle 시작 시 J6를 home c값으로 reset해 누적 회전 차단.
        approach_xy = transit_lift_pose(pick_pose, self.transit_z, reset_c=self.home_posx[5])
        self.publish_status(
            state="moving", phase="approach_path",
            current_target_id=object_id,
            message=f"{korean_label} 픽업 위치로 이동 중입니다.",
            raw_text=raw_text, target=obj, target_pose_preview=preview,
            task_progress={"current": completed, "total": total},
        )
        self._move_linear(approach_xy, vel=SORT_VELOCITY, acc=SORT_ACCEL)
        # pick_pose로 하강 (z floor 클램프 적용)
        self._safe_move_to_pick_pose(
            pick_pose, vel=SORT_PICK_VELOCITY, acc=SORT_PICK_ACCEL,
            context=f"sort id={object_id}",
        )
        # picking — 그리퍼 닫는 중. 카테고리별 descend.
        self.publish_status(
            state="picking",
            current_target_id=object_id,
            message=f"{korean_label} 집는 중입니다.",
            raw_text=raw_text, target=obj, target_pose_preview=preview,
            task_progress={"current": completed, "total": total},
        )
        self._safe_descend_relative(
            descend_mm, vel=SORT_PICK_VELOCITY, acc=SORT_PICK_ACCEL,
            context=f"sort id={object_id} descend={descend_mm:.2f}",
        )
        self._close_gripper()
        verified, grip_width = self._verify_grip(object_id)
        # 파지 실패 시 vision 새 frame으로 같은 객체 재선택 후 재시도.
        retry_count = 0
        while not verified and retry_count < GRIP_RETRY_MAX:
            retry_count += 1
            # 그리퍼 open + 회피 자세 (default home_posx) — 시야 가림 회피.
            self._recover_for_retry(vel=SORT_VELOCITY, acc=SORT_ACCEL)
            time.sleep(GRIP_RETRY_VISION_WAIT_SEC)   # 새 vision frame 수신 대기
            refreshed = self._find_refreshed_object(obj)
            if refreshed is None:
                self.get_logger().warn(
                    f"grip retry {retry_count}: vision에서 매칭 객체 못 찾음 — skip"
                )
                break
            try:
                new_base, src = self._resolve_base_coords_from_obj(refreshed)
            except Exception as exc:                     # noqa: BLE001
                self.get_logger().warn(f"grip retry {retry_count}: base 변환 실패 ({exc}) — skip")
                break
            pick_pose = [new_base["x"], new_base["y"], new_base["z"], pick_pose[3], pick_pose[4], pick_pose[5]]
            self.publish_status(
                state="moving", phase="approach_path",
                current_target_id=object_id,
                message=f"{korean_label} 재접근 중 ({retry_count}/{GRIP_RETRY_MAX})",
                raw_text=raw_text, target=refreshed, target_pose_preview=preview,
                task_progress={"current": completed, "total": total},
            )
            approach_xy = transit_lift_pose(pick_pose, self.transit_z, reset_c=self.home_posx[5])
            self._move_linear(approach_xy, vel=SORT_VELOCITY, acc=SORT_ACCEL)
            self._safe_move_to_pick_pose(
                pick_pose, vel=SORT_PICK_VELOCITY, acc=SORT_PICK_ACCEL,
                context=f"sort retry id={object_id} attempt={retry_count}",
            )
            self._safe_descend_relative(
                descend_mm, vel=SORT_PICK_VELOCITY, acc=SORT_PICK_ACCEL,
                context=f"sort retry id={object_id} attempt={retry_count} descend={descend_mm:.2f}",
            )
            self._close_gripper()
            verified, grip_width = self._verify_grip(object_id)
        if not verified:
            self._open_gripper()
            current = self._get_current_pose()
            lift = transit_lift_pose(current, self.transit_z, reset_c=self.home_posx[5])
            self._move_linear(lift, vel=SORT_PICK_VELOCITY, acc=SORT_PICK_ACCEL)
            self.publish_status(
                state="moving", phase="item_done",
                current_target_id=object_id,
                message=f"{korean_label} 파지 실패 ({retry_count}회 재시도) — 건너뜀 (width={grip_width:.1f}mm)",
                raw_text=raw_text, target=obj, target_pose_preview=preview,
                task_progress={"current": index, "total": total},
                error={"type": "grip_failed", "recoverable": True, "retry": retry_count},
            )
            return
        # transit 고도로 lift — 절대 Z (저공비행 회피)
        current = self._get_current_pose()
        lift = transit_lift_pose(current, self.transit_z)
        self._move_linear(lift, vel=SORT_PICK_VELOCITY, acc=SORT_PICK_ACCEL)
        # drop_high로 transit, 그 후 하강
        self.publish_status(
            state="moving", phase="returning",
            current_target_id=object_id,
            message=f"{korean_label} 드롭 위치로 이동 중입니다.",
            raw_text=raw_text, target=obj, target_pose_preview=preview,
            task_progress={"current": completed, "total": total},
        )
        # transit 고도에서 drop_high XY로 평면 이동 한 번 더 거치도록
        drop_high_at_transit = transit_lift_pose(drop_high, self.transit_z)
        self._move_linear(drop_high_at_transit, vel=SORT_VELOCITY, acc=SORT_ACCEL)
        self._move_linear(drop_high, vel=SORT_VELOCITY, acc=SORT_ACCEL)
        self._move_linear(drop_pose, vel=SORT_VELOCITY, acc=SORT_ACCEL)
        # placing — 그리퍼 여는 중
        self.publish_status(
            state="placing",
            current_target_id=object_id,
            message=f"{korean_label} 슬롯에 놓는 중입니다.",
            raw_text=raw_text, target=obj, target_pose_preview=preview,
            task_progress={"current": completed, "total": total},
        )
        self._open_gripper()
        # 항목 완료 — task_progress.current 증가 (별도 state 없음 spec)
        # 다음 항목 진입 직전이라 state=moving으로 간주
        self.publish_status(
            state="moving", phase="item_done",
            current_target_id=object_id,
            message=f"{korean_label} 정리 완료",
            raw_text=raw_text, target=obj, target_pose_preview=preview,
            task_progress={"current": index, "total": total},
        )


def main(args=None):
    rclpy.init(args=args)
    node = RobotMotionNode()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            node.process_next()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
