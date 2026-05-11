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
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import rclpy
import tf2_ros
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from scipy.spatial.transform import Rotation
from std_msgs.msg import String

from common.coord_transform import coordinates_to_mm, transform_camera_to_base
from common.doobe_node import DoobENode
from common.object_selector import (
    object_is_excluded,
    object_matches_selector,
    parse_selector,
)


# ---------------------------------------------------------------------------
# Environment & defaults
# ---------------------------------------------------------------------------

ROBOT_ID = os.environ.get("ROBOT_ID", "dsr01")
ROBOT_MODEL = os.environ.get("ROBOT_MODEL", "m0609")
# SIM_MODE: gazebo로 설정되면 sim_dsr_shim + sim_gripper로 routing.
# 이전 robot_action_node / robot_sort_node에 있던 검증 패턴을 motion_node로 이식.
SIM_MODE = os.environ.get("ROBOT_SIM_MODE", "").lower() == "gazebo"
SIM_CAMERA_FRAME = os.environ.get("ROBOT_SIM_CAMERA_FRAME", "d435i_color_optical_frame")
SIM_GRIPPER_FRAME = os.environ.get("ROBOT_SIM_GRIPPER_FRAME", "attach_link")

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
# SIM-safe approach lift — pick_pose.z = obj.z + SORT_PICK_Z_OFFSET_MM. SIM에서
# attach_link가 fingertip보다 15mm 위라 obj.z에 그대로 붙으면 descend 후
# 그리퍼가 ground 안으로 박히는 회귀 발생 (이전 robot_sort_node + integration_yun
# 검증). default 0 (real-robot 영향 없음). doobe_gazebo.launch.py가 SIM에서 25로 override.
SORT_PICK_Z_OFFSET_MM = float(os.environ.get("ROBOT_SORT_PICK_Z_OFFSET_MM", "0.0"))
# SIM drop z offset — Firebase bin_positions[*].z는 real-robot flange 기준. SIM의
# attach_link 좌표계로 변환하려면 -185mm 보정 (이전 robot_sort_node 검증값).
# real-robot에선 default 0 (영향 없음). SIM_MODE=True일 때만 _resolve_sort_plan이 적용.
SIM_DROP_Z_OFFSET_MM = float(os.environ.get("ROBOT_SORT_SIM_DROP_Z_OFFSET_MM", "-185.0"))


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
    ("red_bolt", -20.0),      # 빨간 볼트 (다른 볼트보다 얕게 — 헤드 두께 차이)
    ("bolt",     -30.0),      # 빨강 외 모든 볼트
    ("nut",      -17.0),      # 모든 너트
    ("tool",     -15.0),      # 모든 도구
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


# ---------------------------------------------------------------------------
# DSR API loading
# ---------------------------------------------------------------------------

def load_dsr_api(node):
    """DSR_ROBOT2 (real) 또는 sim_dsr_shim (SIM) 통합 surface.

    rclpy node must be created BEFORE this is called — DR_init binds to it.

    SIM 분기: sim_dsr_shim은 movel/mwait/posx/get_current_posx만 제공.
    movej/posj/get_current_posj는 _return_to_home 미사용 경로라 None stub OK
    (RETURN_HOME_AFTER_TASK=0인 SIM에선 호출 안 됨).
    """
    try:
        if SIM_MODE:
            import sim_dsr_shim as api
            return {
                "DR_MV_MOD_REL": api.DR_MV_MOD_REL,
                "get_current_posx": api.get_current_posx,
                "get_current_posj": None,
                "movel": api.movel,
                "movej": None,
                "mwait": api.mwait,
                "posx": api.posx,
                "posj": None,
            }, None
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
        if SIM_MODE:
            from sim_gripper import RG
        else:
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


def load_bin_positions():
    """Return ``(bin_positions, source)`` or raise. JSON env override → Firebase."""
    if BIN_POSITIONS_JSON:
        return load_bin_positions_from_json(BIN_POSITIONS_JSON), f"json:{BIN_POSITIONS_JSON}"
    return load_bin_positions_from_firebase(), f"firebase:{FIREBASE_DB_URL}"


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
    """복귀좌표.z 또는 fallback. (값, 출처).

    SIM_MODE에서는 Firebase 복귀좌표(real-flange 좌표계)를 무시하고
    ROBOT_MOTION_TRANSIT_Z_MM env를 그대로 사용. Firebase z는 ~425mm로
    SIM attach_link 좌표계에선 도달 불가능 — IK 실패 회귀.
    """
    if SIM_MODE:
        return TRANSIT_Z_FALLBACK_MM, f"sim env:{TRANSIT_Z_FALLBACK_MM}mm"
    row = lookup_process2_row("복귀좌표")
    posx = row_to_posx(row) if row else None
    if posx:
        return posx[2], "firebase:process2['복귀좌표'].z"
    return TRANSIT_Z_FALLBACK_MM, f"fallback:{TRANSIT_Z_FALLBACK_MM}mm"


def load_home_posx() -> Tuple[List[float], str]:
    """기준좌표 row → POSX [x,y,z,a,b,c]. 작업 종료 후 복귀 위치.
    Firebase 미가용·row 없음 시 하드코딩 fallback.

    SIM_MODE: Firebase 무시, ORIGIN_POS env 사용 (sim attach_link 좌표계).
    """
    if SIM_MODE:
        return list(ORIGIN_POS), "sim env:ROBOT_SORT_ORIGIN_POS"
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


def transit_lift_pose(current_pose: List[float], transit_z_mm: float) -> List[float]:
    """현재 XY/회전 유지, Z만 transit 고도로. 객체 들고 안전 transit 위해."""
    return [
        float(current_pose[0]),
        float(current_pose[1]),
        float(transit_z_mm),
        float(current_pose[3]),
        float(current_pose[4]),
        float(current_pose[5]),
    ]


def make_drop_high(drop_pose: List[float]) -> List[float]:
    """drop 직전 hover 포즈 (drop Z + DROP_APPROACH_MM)."""
    return list(drop_pose[:2]) + [drop_pose[2] + DROP_APPROACH_MM] + list(drop_pose[3:])


def summarize_plan_items(items):
    """Plan items 잔여 카테고리 요약. UI remaining_summary 갱신용 — 매 publish_status에 동봉되어
    sort_item_done 같은 transient state 놓쳐도 카운트가 정확히 유지됨."""
    summary = {"bolt": 0, "nut": 0, "tool": 0, "total": 0}
    for item in items or []:
        category = (item.get("object") or {}).get("category") or "unknown"
        if category not in summary:
            summary[category] = 0
        summary[category] += 1
        summary["total"] += 1
    return summary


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
        # SIM_MODE: namespace'd node listens on global /tf, /tf_static via remap.
        # Required so get_gripper_to_camera() TF lookup matches Gazebo's global topic.
        sim_cli_args = (
            ["--ros-args", "-r", "tf:=/tf", "-r", "tf_static:=/tf_static"]
            if SIM_MODE else None
        )
        super().__init__("robot_motion_node", namespace=ROBOT_ID, cli_args=sim_cli_args)
        if SIM_MODE:
            self._tf_buffer = tf2_ros.Buffer()
            self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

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
        # Mid-sort fresh-detection round-trip: 매 item 사이 ORIGIN_POS 복귀 후
        # /robot/refresh_vision_request 발행 → server.py가 /vision/refresh_response로
        # 단발 detection 응답. plan[idx:] 좌표를 fresh frame 기준으로 재해석해
        # 이전 pick에서 부딪쳐 미세 시프트된 객체 좌표 회귀 방지.
        self.refresh_request_pub = self.create_publisher(String, "/robot/refresh_vision_request", 10)
        self.create_subscription(String, "/vision/refresh_response", self.on_refresh_response, 10)
        self._latest_refresh_vision = None
        self._refresh_lock = threading.Lock()

        # STOP handling: ReentrantCallbackGroup로 motion 진행 중에도 /system/command
        # action='stop'을 즉시 받아 _abort_requested 셋 + sim_dsr_shim.cancel_motion()
        # 호출. main()이 MultiThreadedExecutor를 써야 효과 있음 (single-threaded는 queue됨).
        self._abort_requested = False
        self._stop_callback_group = ReentrantCallbackGroup()
        self.create_json_subscription(
            "/system/command",
            self.on_system_command,
            callback_group=self._stop_callback_group,
        )
        if SIM_MODE:
            try:
                import sim_dsr_shim as _shim
                _shim.clear_cancel()
            except Exception:
                pass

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
        """Called from main spin loop. Dispatches one queued item if free.
        Stale abort flag reset: STOP이 idle 시점에 들어왔으면 cancel_motion()이 no-op이라
        _abort_cleanup이 호출 안 됨 → 다음 task 진입 시 flag만 reset (기존 robot_sort_node 검증)."""
        if self.busy:
            return
        if self._abort_requested and not self.pending_tasks and not self.pending_candidates:
            # idle 상태에서 STOP만 떨어진 케이스 — flag만 reset
            self.get_logger().info("Stale abort flag (idle) — resetting")
            self._abort_requested = False
            if SIM_MODE:
                try:
                    import sim_dsr_shim
                    sim_dsr_shim.clear_cancel()
                except Exception:
                    pass
        # sort priority (배치 진행 중이라면 단발 pick은 후순위)
        if self.pending_tasks:
            task = self.pending_tasks.pop(0)
            if self._abort_requested:
                self.get_logger().info("Stale abort flag — resetting and processing new task")
                self._abort_requested = False
                if SIM_MODE:
                    try:
                        import sim_dsr_shim
                        sim_dsr_shim.clear_cancel()
                    except Exception:
                        pass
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
        posx = self.dsr_api["posx"]
        v = SORT_VELOCITY if vel is None else vel
        a = SORT_ACCEL if acc is None else acc
        if relative:
            self.dsr_api["movel"](posx(pose), vel=v, acc=a, mod=self.dsr_api["DR_MV_MOD_REL"])
        else:
            self.dsr_api["movel"](posx(pose), vel=v, acc=a)
        self.dsr_api["mwait"]()

    def _close_gripper(self):
        if not self.gripper:
            raise RuntimeError(self.gripper_error or "gripper unavailable")
        self.gripper.close_gripper()
        time.sleep(0.8)

    def _open_gripper(self):
        if not self.gripper:
            raise RuntimeError(self.gripper_error or "gripper unavailable")
        self.gripper.open_gripper()
        time.sleep(0.8)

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
            message=f"{object_id} approach pose 준비 완료. DRY_RUN={DRY_RUN}",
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
            message=f"{object_id} approach pose로 저속 이동 중입니다.",
            raw_text=raw_text, target=candidate, target_pose_preview=preview,
            task_progress={"current": 0, "total": 1},
        )
        self._move_linear(approach_pose, vel=APPROACH_VELOCITY, acc=APPROACH_ACCEL)

        # phase=approach_reached
        self.publish_status(
            state="moving", phase="approach_reached",
            current_target_id=object_id,
            message=f"{object_id} approach pose 도착.",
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
            message=f"{object_id} pick pose로 내려가 그리퍼를 닫습니다.",
            raw_text=raw_text, target=candidate, target_pose_preview=preview,
            task_progress={"current": 1, "total": 1},
        )
        try:
            self._move_linear(pick_pose, vel=PICK_VELOCITY, acc=PICK_ACCEL)
            self._close_gripper()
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
            message=f"{object_id} 집기 동작 완료. 기준좌표에서 대기 중입니다.",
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
        gripper_to_camera = self.get_gripper_to_camera()
        robot_pose = self._get_current_pose()
        base = transform_camera_to_base(camera_coords, robot_pose, gripper_to_camera, camera_unit)
        return base, "camera_coordinates"

    # ---- Sort dispatch ("정리해줘") ------------------------------------

    # ---- STOP handling --------------------------------------------------

    def on_system_command(self, payload: dict):
        """STOP 처리. ReentrantCallbackGroup이라 motion 진행 중에도 호출됨.
        action=='stop'이면 _abort_requested=True + (SIM) sim_dsr_shim.cancel_motion()."""
        if payload.get("action") == "stop":
            self.get_logger().info("STOP 명령 수신 — 진행 중 모션 중단 요청")
            self._abort_requested = True
            if SIM_MODE:
                try:
                    import sim_dsr_shim
                    sim_dsr_shim.cancel_motion()
                    self.get_logger().info("sim_dsr_shim.cancel_motion() called")
                except Exception as exc:
                    self.get_logger().warn(f"sim cancel 호출 실패: {exc}")

    def _abort_cleanup(self, raw_text: str = ""):
        """Post-abort: open gripper + ORIGIN 복귀 + queue 비우기 + idle 발행 + flag reset."""
        self.get_logger().info("Abort cleanup: open gripper + ORIGIN_POS 복귀 + queue clear")
        if SIM_MODE:
            try:
                import sim_dsr_shim
                sim_dsr_shim.clear_cancel()
            except Exception:
                pass
        if self.gripper:
            try:
                self._open_gripper()
            except Exception as exc:
                self.get_logger().warn(f"abort cleanup open_gripper 실패: {exc}")
        try:
            self._move_linear(ORIGIN_POS, vel=SORT_VELOCITY, acc=SORT_ACCEL)
        except Exception as exc:
            self.get_logger().error(f"abort ORIGIN_POS 복귀 실패: {exc}")
        self.pending_tasks.clear()
        self.pending_candidates.clear()
        self._abort_requested = False
        zero_summary = {"bolt": 0, "nut": 0, "tool": 0, "total": 0}
        self.publish_status(
            state="idle",
            current_target_id=None,
            message="STOP 처리 완료. 기준좌표 대기 중.",
            raw_text=raw_text,
            target_pose_preview={"remaining_summary": zero_summary},
            task_progress={"current": 0, "total": 0},
        )

    # ---- mid-sort refresh ---------------------------------------------

    def on_refresh_response(self, msg):
        """server.py가 보낸 fresh YOLO frame 캐시. timestamp로 freshness 판정."""
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self._refresh_lock:
            self._latest_refresh_vision = payload

    def _match_object(self, old_obj, old_pick_pose, new_objects):
        """category+color+shape 일치하는 가장 가까운 detection 선택.

        거리 제한 없이 identity 기반 매칭 — 사용자가 객체를 임의 거리로 옮겨도
        추적 가능. 같은 종류 객체가 여러 개일 땐 거리 기반 closest로 disambiguate.
        호출측은 1:1 보장 위해 매칭된 obj를 후보 풀에서 제거해야 함
        (refresh_remaining_plan 참조).
        """
        old_category = old_obj.get("category")
        old_color = old_obj.get("color")
        old_shape = old_obj.get("shape")
        best = None
        best_dist = float("inf")
        for obj in new_objects:
            if obj.get("category") != old_category:
                continue
            if old_color and obj.get("color") != old_color:
                continue
            if old_shape and obj.get("shape") != old_shape:
                continue
            try:
                coords, _ = self._resolve_base_coords_from_obj(obj)
            except Exception:
                continue
            dx = coords["x"] - old_pick_pose[0]
            dy = coords["y"] - old_pick_pose[1]
            dist = (dx * dx + dy * dy) ** 0.5
            if dist < best_dist:
                best = obj
                best_dist = dist
        return best

    def refresh_remaining_plan(self, plan, current_index, raw_text):
        """ORIGIN_POS 복귀 후 server에 fresh detection 요청 → 잔여 plan 좌표 갱신.

        current_index: 직전에 완료한 item의 1-based index. plan[current_index:]가
        아직 처리 안 한 잔여 — 이들의 pick_pose를 fresh frame 기준으로 update.

        DRY_RUN 또는 EXECUTE_SORT 꺼짐: 실제 모션 안 하므로 refresh 의미 없음, skip.

        Single-threaded executor 환경에서 motion 진행 중 callback이 멈추므로
        wait 루프에서 rclpy.spin_once를 명시 호출해 subscriber callback drain.
        """
        remaining = plan[current_index:]
        if not remaining:
            return
        if DRY_RUN or not EXECUTE_SORT:
            return

        # 1. 관측 자세로 복귀 (ORIGIN_POS — 카메라 시야 원복).
        # SIM에선 ROBOT_SORT_ORIGIN_POS env로 home pose override 필수 (HOME_POSX_FALLBACK은 real-robot).
        try:
            self._move_linear(ORIGIN_POS, vel=SORT_VELOCITY, acc=SORT_ACCEL)
        except Exception as exc:
            self.get_logger().warn(f"Refresh: home 복귀 실패 — 기존 좌표 유지 ({exc})")
            return

        # movel은 SETTLE_TIMEOUT 3s 내에 못 settle하면 0.05 rad+ 오차 남은 채 리턴.
        # → camera frame 캡처 시 robot pose가 commanded ORIGIN과 달라 transform bias
        # (xy 50~100mm) 발생. 명시적으로 xy 5mm 내 도달 polling — 최대 3s.
        deadline = time.monotonic() + 3.0
        settle_tolerance_mm = 5.0
        while time.monotonic() < deadline:
            cur = self._get_current_pose()
            xy_err = max(abs(cur[0] - ORIGIN_POS[0]), abs(cur[1] - ORIGIN_POS[1]))
            if xy_err < settle_tolerance_mm:
                break
            time.sleep(0.05)
        else:
            cur = self._get_current_pose()
            self.get_logger().warn(
                f"Refresh: ORIGIN settle timeout — "
                f"xy err=({cur[0]-ORIGIN_POS[0]:+.1f},{cur[1]-ORIGIN_POS[1]:+.1f})mm 잔존, 진행"
            )
        # 추가 50ms — joint state 다음 cycle도 받기
        time.sleep(0.05)

        # 2. phase=observing 발행 — UI에 재감지 시점 알림 (server YOLO도 unpause 예외 트리거)
        self.publish_status(
            state="moving", phase="observing",
            current_target_id=None,
            message="잔여 객체 좌표 재감지 중",
            raw_text=raw_text,
            task_progress={"current": current_index, "total": len(plan)},
        )

        # 3. 직전 응답 timestamp 스냅샷 → 이후 들어오는 응답만 사용 (stale 캐시 무시)
        with self._refresh_lock:
            seen_before = self._latest_refresh_vision.get("timestamp") if self._latest_refresh_vision else None

        # 4. server에 단발 detection 요청
        req = String()
        req.data = json.dumps({"command_id": f"refresh_{int(time.time() * 1000)}"})
        self.refresh_request_pub.publish(req)

        # 5. fresh frame 도착 대기 (최대 1.5초). MultiThreadedExecutor가 별도 thread에서
        # spin 중이라 on_refresh_response 콜백은 자동 발화 — 여기선 cache poll만.
        deadline = time.monotonic() + 1.5
        fresh = None
        while time.monotonic() < deadline:
            time.sleep(0.05)
            with self._refresh_lock:
                cur = self._latest_refresh_vision
            if cur and cur.get("timestamp") != seen_before:
                fresh = cur
                break

        if not fresh:
            self.get_logger().warn("Refresh: fresh vision 못 받음 — 기존 좌표 유지")
            return

        new_objects = fresh.get("objects") or []
        # 1:1 mapping — 매칭된 detection은 후보 풀에서 제거해 다음 item과 충돌 방지.
        # identity 비교(`is not`)로 같은 dict가 우연히 equal해도 안전.
        candidates = list(new_objects)
        updated = 0
        for item in remaining:
            old_obj = item["object"]
            old_x, old_y, old_z = item["pick_pose"][0], item["pick_pose"][1], item["pick_pose"][2]
            match = self._match_object(old_obj, item["pick_pose"], candidates)
            if not match:
                self.get_logger().warn(
                    f"Refresh: no match for {old_obj.get('id')} "
                    f"(cat={old_obj.get('category')} color={old_obj.get('color')}) "
                    f"in {len(candidates)} remaining candidates — keep old coords"
                )
                continue
            try:
                new_coords, source = self._resolve_base_coords_from_obj(match)
            except Exception as exc:
                self.get_logger().warn(f"Refresh transform failed for {old_obj.get('id')}: {exc}")
                continue
            candidates = [c for c in candidates if c is not match]
            # SIM: depth percentile이 가끔 노이즈 픽셀 잡아 obj.z가 +25mm까지 튐.
            # 너트/볼트는 테이블 위 z=1~15mm 범위라 0~20mm로 clamp. real-robot은 환경 다르니
            # SIM_MODE에서만 적용. env로 임계 조정 가능.
            if SIM_MODE:
                z_max = float(os.environ.get("ROBOT_SORT_REFRESH_Z_MAX_MM", "20.0"))
                z_min = float(os.environ.get("ROBOT_SORT_REFRESH_Z_MIN_MM", "0.0"))
                clamped_z = max(z_min, min(new_coords["z"], z_max))
                if clamped_z != new_coords["z"]:
                    self.get_logger().info(
                        f"Refresh z clamped: {new_coords['z']:.1f} → {clamped_z:.1f}mm "
                        f"(SIM workspace 0~20mm)"
                    )
                    new_coords["z"] = clamped_z
            item["pick_pose"][0] = new_coords["x"]
            item["pick_pose"][1] = new_coords["y"]
            item["pick_pose"][2] = new_coords["z"] + SORT_PICK_Z_OFFSET_MM
            item["object"] = match
            item["coordinate_source"] = f"{source}+refresh"
            updated += 1
            dx = new_coords["x"] - old_x
            dy = new_coords["y"] - old_y
            self.get_logger().info(
                f"Refresh updated {old_obj.get('id')}: "
                f"({old_x:.1f},{old_y:.1f},{old_z:.1f}) → "
                f"({item['pick_pose'][0]:.1f},{item['pick_pose'][1]:.1f},{item['pick_pose'][2]:.1f})  "
                f"shift Δ=({dx:+.1f},{dy:+.1f})mm"
            )
        self.get_logger().info(f"Refresh: {updated}/{len(remaining)} 좌표 갱신 (fresh objects={len(new_objects)})")

    def _dispatch_sort(self, task: Dict[str, Any]) -> None:
        command = task.get("command") or {}
        raw_text = command.get("raw_text", "")

        if command.get("action") == "stop":
            self.publish_status(
                state="idle",
                message="정지 명령을 받았습니다.",
                raw_text=raw_text,
                task_progress={"current": 0, "total": 0},
            )
            return

        if self.bin_error:
            self.get_logger().error(f"sort: bin positions unavailable: {self.bin_error}")
            self.publish_status(
                state="error",
                error={"type": "internal", "recoverable": False, "retry": 0},
                message=f"정리통 좌표 로드 실패: {self.bin_error}",
                raw_text=raw_text,
                task_progress={"current": 0, "total": 0},
            )
            return

        plan, errors = self._resolve_sort_plan(task)
        for obj, reason in errors:
            self.get_logger().warn(f"Skipping {obj.get('id')}: {reason}")
        total = len(plan)
        initial_summary = summarize_plan_items(plan)

        # SIM gz_gripper plugin이 시작 시 가까운 객체에 auto-attach 하는 케이스가 있어
        # 이전 세션 잔재(`already holding nut_X`)가 다음 sort의 첫 close를 ignore시킴.
        # 시작 시점에 강제 open으로 detach 신호를 보내 clean state 보장.
        try:
            self._open_gripper()
        except Exception as exc:
            self.get_logger().warn(f"sort 시작 gripper open 실패 (무시): {exc}")

        # 시작 — phase=sorting_loop (구 sorting)
        self.publish_status(
            state="moving", phase="sorting_loop",
            message=f"정리 작업 시작: 대상 {total}개",
            raw_text=raw_text,
            target_pose_preview={"remaining_summary": initial_summary},
            task_progress={"current": 0, "total": total},
        )

        for idx, item in enumerate(plan, start=1):
            if self._abort_requested:
                self._abort_cleanup(raw_text=raw_text)
                return
            # 모든 item 전에 refresh — 명령 시점 snapshot은 STT/parse/네트워크 지연으로
            # 100~500ms stale 가능. 매 pick 직전 fresh detection으로 일관성 보장.
            # 직전 pick에서 인접 객체 시프트되는 케이스도 동일 로직으로 보정.
            self.refresh_remaining_plan(plan, idx - 1, raw_text)
            if self._abort_requested:
                self._abort_cleanup(raw_text=raw_text)
                return
            try:
                self._execute_sort_item(item, idx, total, raw_text, plan)
            except Exception as exc:
                # 1) abort 요청 (STOP) — sim cancel 포함 → cleanup 후 리턴
                is_cancel = self._abort_requested
                if SIM_MODE and not is_cancel:
                    try:
                        import sim_dsr_shim
                        if isinstance(exc, sim_dsr_shim.CancelledError):
                            is_cancel = True
                    except Exception:
                        pass
                if is_cancel:
                    self._abort_cleanup(raw_text=raw_text)
                    return
                # 2) 그 외 예외 — error state 발행 + 종료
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

        # 최종 idle + task_progress.current=total (기준좌표 도착) — remaining 0 명시
        zero_summary = {"bolt": 0, "nut": 0, "tool": 0, "total": 0}
        self.publish_status(
            state="idle",
            message=f"정리 작업 완료: {total}개. 기준좌표에서 대기 중입니다.",
            raw_text=raw_text,
            target_pose_preview={"remaining_summary": zero_summary},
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
                base_coords["x"], base_coords["y"], base_coords["z"] + SORT_PICK_Z_OFFSET_MM,
                ORIGIN_POS[3], ORIGIN_POS[4], pick_rz,
            ]
            drop_pose_adjusted = [float(v) for v in drop_pose[:6]]
            if SIM_MODE:
                # Firebase bin_positions[*].z는 real-flange 기준 — sim attach_link
                # 좌표계로 변환 (-185mm). robot_sort_node 검증 패턴.
                drop_pose_adjusted[2] += SIM_DROP_Z_OFFSET_MM
            plan.append({
                "object": obj,
                "item_label": item_label,
                "coordinate_source": source,
                "pick_pose": pick_pose,
                "drop_pose": drop_pose_adjusted,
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

    def get_gripper_to_camera(self):
        """4×4 gripper→camera transform (translation in mm). 1회 캐시.

        SIM_MODE: TF lookup SIM_GRIPPER_FRAME → SIM_CAMERA_FRAME (URDF static).
        Real mode: GRIPPER_TO_CAMERA_PATH .npy (hand-eye calibration).
        """
        if hasattr(self, "_gripper_to_camera_cache"):
            return self._gripper_to_camera_cache
        if SIM_MODE:
            deadline = time.monotonic() + 10.0
            last_exc = None
            while time.monotonic() < deadline:
                try:
                    tf = self._tf_buffer.lookup_transform(
                        SIM_GRIPPER_FRAME,
                        SIM_CAMERA_FRAME,
                        rclpy.time.Time(),
                        timeout=Duration(seconds=0.5),
                    )
                    t = tf.transform.translation
                    r = tf.transform.rotation
                    M = np.eye(4)
                    R_mat = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
                    M[:3, :3] = R_mat
                    M[:3, 3] = [t.x * 1000, t.y * 1000, t.z * 1000]  # m -> mm
                    self._gripper_to_camera_cache = M
                    self.get_logger().info(
                        f"sim gripper->camera (TF {SIM_GRIPPER_FRAME}->{SIM_CAMERA_FRAME}):\n"
                        f"  translation_mm = ({M[0,3]:7.1f}, {M[1,3]:7.1f}, {M[2,3]:7.1f})"
                    )
                    return M
                except Exception as exc:
                    last_exc = exc
                    # MultiThreadedExecutor가 spin 중이면 callback 자동 발화 — sleep만으로 OK.
                    # 단 init 시점엔 executor 미시작이므로 spin_once 호출.
                    time.sleep(0.3)
            raise RuntimeError(
                f"TF lookup {SIM_GRIPPER_FRAME}->{SIM_CAMERA_FRAME} timeout: {last_exc}"
            )
        if not os.path.exists(GRIPPER_TO_CAMERA_PATH):
            raise FileNotFoundError(GRIPPER_TO_CAMERA_PATH)
        return GRIPPER_TO_CAMERA_PATH

    def _resolve_base_coords_from_obj(self, obj):
        """비전 객체 dict에서 base 좌표 도출. coordinate_frame 인지.
        SIM_MODE: TF lookup된 4×4 matrix 사용. Real: .npy file path."""
        rb = obj.get("robot_base_coordinates")
        unit = obj.get("robot_base_unit") or obj.get("coordinate_unit") or "mm"
        if rb:
            return coordinates_to_mm(rb, unit), "robot_base_coordinates"
        cam = obj.get("coordinates") or obj.get("camera_coordinates")
        cam_unit = obj.get("coordinate_unit") or "mm"
        if not cam:
            raise ValueError("object has no coordinates")
        gripper_to_camera = self.get_gripper_to_camera()
        robot_pose = self._get_current_pose()
        return transform_camera_to_base(cam, robot_pose, gripper_to_camera, cam_unit), "camera_coordinates"

    def _execute_sort_item(self, item, index, total, raw_text, plan):
        obj = item["object"]
        object_id = obj.get("id")
        item_label = item["item_label"]
        pick_pose = item["pick_pose"]
        drop_pose = item["drop_pose"]
        drop_high = make_drop_high(drop_pose)
        completed = index - 1
        category = obj.get("category")
        descend_mm, descend_source = descend_mm_for(obj)

        # remaining_summary: live 잔여 카운트. item N in-flight일 때(ready/picking/placing)는
        # 자기 포함, item_done 후엔 빠짐. UI가 transient sort_item_done 상태 놓쳐도 정확.
        remaining_during = summarize_plan_items(plan[index - 1:])
        remaining_after = summarize_plan_items(plan[index:])

        preview = {
            "item_label": item_label,
            "coordinate_source": item.get("coordinate_source"),
            "pick_pose": pick_pose,
            "drop_pose": drop_pose,
            "drop_approach_pose": drop_high,
            "pick_descend_mm": descend_mm,
            "transit_z_mm": self.transit_z,
            "travel_vel": SORT_VELOCITY,
            "travel_acc": SORT_ACCEL,
            "pick_vel": SORT_PICK_VELOCITY,
            "pick_acc": SORT_PICK_ACCEL,
            "dry_run": DRY_RUN,
            "execute_sort": EXECUTE_SORT,
            "remaining_summary": remaining_during,
        }
        preview_done = {**preview, "remaining_summary": remaining_after}

        # phase=item_ready (구 sort_item_ready)
        self.publish_status(
            state="moving", phase="item_ready",
            current_target_id=object_id,
            message=f"{item_label} 정리 pose 준비 완료",
            raw_text=raw_text, target=obj, target_pose_preview=preview,
            task_progress={"current": completed, "total": total},
        )
        self.get_logger().info(
            f"sort {index}/{total}: {object_id} {item_label} cat={category} descend={descend_mm}mm ({descend_source})"
        )

        if DRY_RUN or not EXECUTE_SORT:
            self.get_logger().info(
                f"sort dry-run (DRY_RUN={DRY_RUN} EXECUTE_SORT={EXECUTE_SORT}): "
                f"motion skipped for {object_id}"
            )
            # task_progress.current 증가만 (구 sort_item_done) — remaining_summary는 자기 빠진 후 카운트
            self.publish_status(
                state="moving", phase="item_done",
                current_target_id=object_id,
                message=f"{item_label} (dry) 처리 완료",
                raw_text=raw_text, target=obj, target_pose_preview=preview_done,
                task_progress={"current": index, "total": total},
            )
            return

        # transit → pick xy (안전 고도에서 평면 이동)
        approach_xy = transit_lift_pose(pick_pose, self.transit_z)
        self.publish_status(
            state="moving", phase="approach_path",
            current_target_id=object_id,
            message=f"{item_label} 픽업 위치로 이동",
            raw_text=raw_text, target=obj, target_pose_preview=preview,
            task_progress={"current": completed, "total": total},
        )
        self._move_linear(approach_xy, vel=SORT_VELOCITY, acc=SORT_ACCEL)
        # pick_pose로 하강
        self._move_linear(pick_pose, vel=SORT_PICK_VELOCITY, acc=SORT_PICK_ACCEL)
        # picking — 그리퍼 닫는 중. 카테고리별 descend.
        self.publish_status(
            state="picking",
            current_target_id=object_id,
            message=f"{item_label} 집는 중",
            raw_text=raw_text, target=obj, target_pose_preview=preview,
            task_progress={"current": completed, "total": total},
        )
        self._move_linear([0, 0, descend_mm, 0, 0, 0], relative=True,
                          vel=SORT_PICK_VELOCITY, acc=SORT_PICK_ACCEL)
        self._close_gripper()
        # transit 고도로 lift — 절대 Z (저공비행 회피).
        # orientation은 pick_pose 명령값 사용. _get_current_pose()의 FK readback은
        # ry≈180 ZYZ 짐벌락 + 수렴 오차로 α/γ 분할이 점프해 다음 IK seed를 오염시킴.
        # XY는 sim physics drift 가능성으로 readback 사용.
        current = self._get_current_pose()
        lift = transit_lift_pose(
            [current[0], current[1], current[2], pick_pose[3], pick_pose[4], pick_pose[5]],
            self.transit_z,
        )
        self._move_linear(lift, vel=SORT_PICK_VELOCITY, acc=SORT_PICK_ACCEL)
        # drop_high로 transit, 그 후 하강
        self.publish_status(
            state="moving", phase="returning",
            current_target_id=object_id,
            message=f"{item_label} 드롭 위치로 이동",
            raw_text=raw_text, target=obj, target_pose_preview=preview,
            task_progress={"current": completed, "total": total},
        )
        # ORIGIN_POS XY 경유 — IK seed 리셋. drop bin 방향은 ORIGIN과 다른 ZYZ
        # 분기에 있을 수 있어 LMA solver가 poisoned seed에서 수렴 실패하던 회귀 방어.
        origin_at_transit = transit_lift_pose(ORIGIN_POS, self.transit_z)
        self._move_linear(origin_at_transit, vel=SORT_VELOCITY, acc=SORT_ACCEL)
        # 손목만 bin orientation으로 회전 (xy는 ORIGIN 유지) — bin이 reach 멀고
        # ORIGIN과 손목 자세 차이 (ZYZ rz1-rz3 ~85°) 클 때, 이 회전 + translation을
        # 한 번에 풀려 하면 LMA가 지역 minima에 빠져 IK rc=-101 실패. 회전을 먼저
        # 처리해 wrist 자세 정렬 후 translation은 자세 유지 단순 이동.
        origin_with_bin_orientation = list(origin_at_transit[:3]) + list(drop_pose[3:6])
        self._move_linear(origin_with_bin_orientation, vel=SORT_VELOCITY, acc=SORT_ACCEL)
        # transit 고도에서 drop_high XY로 평면 이동 한 번 더 거치도록
        drop_high_at_transit = transit_lift_pose(drop_high, self.transit_z)
        self._move_linear(drop_high_at_transit, vel=SORT_VELOCITY, acc=SORT_ACCEL)
        self._move_linear(drop_high, vel=SORT_VELOCITY, acc=SORT_ACCEL)
        self._move_linear(drop_pose, vel=SORT_VELOCITY, acc=SORT_ACCEL)
        # placing — 그리퍼 여는 중
        self.publish_status(
            state="placing",
            current_target_id=object_id,
            message=f"{item_label} 슬롯에 놓는 중",
            raw_text=raw_text, target=obj, target_pose_preview=preview,
            task_progress={"current": completed, "total": total},
        )
        self._open_gripper()
        # 항목 완료 — task_progress.current 증가 (별도 state 없음 spec)
        # 다음 항목 진입 직전이라 state=moving으로 간주. remaining_summary는 자기 빠진 카운트.
        self.publish_status(
            state="moving", phase="item_done",
            current_target_id=object_id,
            message=f"{item_label} 정리 완료",
            raw_text=raw_text, target=obj, target_pose_preview=preview_done,
            task_progress={"current": index, "total": total},
        )


def main(args=None):
    rclpy.init(args=args)
    node = RobotMotionNode()
    # MultiThreadedExecutor + ReentrantCallbackGroup on /system/command lets the STOP
    # callback fire while a long blocking movel() / batch loop is in progress. Without
    # this, single-threaded spin would queue STOP until the entire batch finishes —
    # making mid-batch abort impossible (옛 robot_sort_node 검증 패턴).
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        while rclpy.ok():
            time.sleep(0.05)
            node.process_next()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
