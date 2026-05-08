"""DooB-E home recovery utility.

임의의 자세에서 작동을 강제종료한 뒤 안전한 시작 자세로 복귀시키는 일회성 노드.
joint-space ``movej`` 사용 — 카르테시안 ``movel``보다 singularity 위험이 적고,
어떤 자세에서 호출해도 결정적으로 같은 자세로 수렴.

home 자세 정의 정책 (안전성 + 데이터 주도성 균형):
  - **실제 movej 타겟 (POSJ)**: 하드코딩 — 안전성 우선. Firebase 의존하면
    홈 복귀가 Firebase 미가용 시 fail. 복귀는 fallback path 자체이므로
    이중 fallback 위험. 환경변수 ROBOT_HOME_POSJ로만 override 허용.
  - **참조 비교용 POSX**: Firebase ``factory_operations/prosess2['기준좌표']``
    row가 있으면 그걸 사용, 없으면 하드코딩 fallback. 도달 후 actual posx와
    diff 표시 — 한인희가 Firebase에서 기준좌표 갱신 시 코드 수정 없이 반영.

전제조건:
    roboton(또는 virtualon) 떠 있어 DSR ROS2 bringup이 살아 있을 것.
    다른 노드가 모터를 점유 중이지 않을 것 (강제종료 직후라면 안전).

⚠ launch가 떠 있는 상태에서 호출하면 DSR API 단일 lock 충돌로 hang할 수 있음.
   robot_motion_node가 실행 중이면 startup 시 WARN 로그 표시 — Ctrl+C 후 launch
   종료하고 재시도 권장. motion_node가 idle 상태라도 안전 보장은 못 함.

실행:
    ros2 run doobe_bringup robot_home

환경변수 (선택):
    ROBOT_HOME_POSJ          "j1,j2,j3,j4,j5,j6" — home joint 자세 override (deg)
    ROBOT_HOME_VEL           movej 속도 (deg/s, 기본 30)
    ROBOT_HOME_ACC           movej 가속도 (deg/s^2, 기본 30)
    ROBOT_HOME_OPEN_GRIPPER  도달 후 그리퍼 자동 open (기본 1=on)
    ROBOT_ID/MODEL           motion_node와 동일 컨벤션 (dsr01 / m0609)
    ROBOT_FIREBASE_KEY / ROBOT_FIREBASE_DB_URL — 기준좌표 조회용 (선택)
"""
import os
import sys
from pathlib import Path
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node


ROBOT_ID = os.environ.get("ROBOT_ID", "dsr01")
ROBOT_MODEL = os.environ.get("ROBOT_MODEL", "m0609")

# Firebase 미가용 시 fallback. movej의 안전 default. 2026-05-08 라이브 Firebase 값으로 sync.
# 환경변수 ROBOT_HOME_POSJ로 override 가능. 한인희가 Firebase process2['기준좌표'] 갱신 시 자동 반영.
DEFAULT_HOME_POSJ = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]
DEFAULT_HOME_POSX = [367.64, 7.38, 425.07, 90.06, 179.97, 89.9]

VEL = float(os.environ.get("ROBOT_HOME_VEL", "30.0"))
ACC = float(os.environ.get("ROBOT_HOME_ACC", "30.0"))

# 복귀 후 그리퍼 자동 open — pick으로 객체 잡은 상태에서 호출 시 기준좌표에서 release.
# 잡은 게 없어도 빈 open은 무해. 비활성화하려면 ROBOT_HOME_OPEN_GRIPPER=0.
OPEN_GRIPPER_AT_HOME = os.environ.get("ROBOT_HOME_OPEN_GRIPPER", "1").lower() not in {"0", "false", "no", "off"}
GRIPPER_ENABLED = os.environ.get("ROBOT_GRIPPER_ENABLED", "1").lower() not in {"0", "false", "no", "off"}
GRIPPER_NAME = os.environ.get("ROBOT_GRIPPER_NAME", "rg2")
TOOLCHARGER_IP = os.environ.get("ROBOT_TOOLCHARGER_IP", "192.168.1.1")
TOOLCHARGER_PORT = os.environ.get("ROBOT_TOOLCHARGER_PORT", "502")

# Firebase config (motion_node와 동일 default — 같은 키 파일 공유)
FIREBASE_KEY_PATH = os.environ.get(
    "ROBOT_FIREBASE_KEY",
    os.path.abspath(os.path.join(
        os.path.dirname(os.path.realpath(__file__)),
        "..", "..", "robot_motion_node", "robot_motion_node", "serviceAccountKey.json",
    )),
)
FIREBASE_DB_URL = os.environ.get(
    "ROBOT_FIREBASE_DB_URL",
    "https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app",
)


def parse_home_override(spec):
    if not spec:
        return None
    parts = [p.strip() for p in spec.replace(";", ",").split(",") if p.strip()]
    if len(parts) != 6:
        raise SystemExit(f"ROBOT_HOME_POSJ는 6개 값 필요 (받은 값: {len(parts)}개)")
    try:
        return [float(p) for p in parts]
    except ValueError as exc:
        raise SystemExit(f"ROBOT_HOME_POSJ 파싱 실패: {exc}")


def fmt(values):
    return "[" + ", ".join(f"{v:.2f}" for v in values) + "]"


def normalize_pose(value):
    """DSR_ROBOT2 query 결과를 6-요소 list로 정규화.

    - ``get_current_posx()``는 ``(pose_array, sol_num)`` 튜플 → ``[0]``이 6-tuple
    - ``get_current_posj()``는 그냥 6-요소 배열 → ``[0]``이 scalar (numpy.float64)
    두 형식 모두 처리. 실패 시 None.
    """
    if value is None:
        return None
    if hasattr(value, "__len__") and len(value) > 0:
        first = value[0]
        # 첫 요소가 list-able이면 그게 pose, 아니면 value 자체가 pose
        if hasattr(first, "__len__"):
            return [float(v) for v in first]
        return [float(v) for v in value]
    return None


def load_gripper():
    """그리퍼 핸들 로드. 실패 시 (None, error_msg) — homing은 그리퍼 없이도 진행."""
    if not GRIPPER_ENABLED:
        return None, "gripper disabled by ROBOT_GRIPPER_ENABLED"
    try:
        from robot_control.onrobot import RG
        return RG(GRIPPER_NAME, TOOLCHARGER_IP, TOOLCHARGER_PORT), None
    except Exception as exc:
        return None, str(exc)


def _fetch_firebase_reference_row() -> Optional[dict]:
    """Firebase ``factory_operations/prosess2``에서 ``item == '기준좌표'``인 row dict 반환.
    Firebase 미가용·키 없음·row 없음 시 None."""
    try:
        import firebase_admin
        from firebase_admin import credentials, db
        if not Path(FIREBASE_KEY_PATH).exists():
            return None
        if not firebase_admin._apps:
            firebase_admin.initialize_app(
                credentials.Certificate(FIREBASE_KEY_PATH),
                {"databaseURL": FIREBASE_DB_URL},
            )
        process2 = db.reference("factory_operations/prosess2").get()
        rows = []
        if isinstance(process2, list):
            rows = [v for v in process2 if v is not None]
        elif isinstance(process2, dict):
            rows = [v for k, v in sorted(process2.items(), key=lambda x: int(x[0])) if v is not None]
        for row in rows:
            if isinstance(row, dict) and row.get("item") == "기준좌표":
                return row
        return None
    except Exception:
        return None


def load_firebase_reference_posx() -> Tuple[List[float], str]:
    """기준좌표 row → POSX [x,y,z,a,b,c] (XYZABC, mm/deg). 실패 시 하드코딩 fallback."""
    row = _fetch_firebase_reference_row()
    if row:
        vals = [row.get(k) for k in ("x", "y", "z", "a", "b", "c")]
        if all(v is not None for v in vals):
            try:
                return [float(v) for v in vals], "firebase:process2['기준좌표']"
            except (TypeError, ValueError):
                pass
    return DEFAULT_HOME_POSX, "fallback (firebase miss)"


def load_firebase_reference_posj() -> Tuple[List[float], str]:
    """기준좌표 row → POSJ [j1..j6] (deg). movej 타겟. 실패 시 하드코딩 fallback."""
    row = _fetch_firebase_reference_row()
    if row:
        vals = [row.get(k) for k in ("j1", "j2", "j3", "j4", "j5", "j6")]
        if all(v is not None for v in vals):
            try:
                return [float(v) for v in vals], "firebase:process2['기준좌표']"
            except (TypeError, ValueError):
                pass
    return list(DEFAULT_HOME_POSJ), "fallback (firebase miss)"


def main(args=None):
    # POSJ 우선순위: ENV override > Firebase 기준좌표 > 하드코딩 fallback
    env_override = parse_home_override(os.environ.get("ROBOT_HOME_POSJ"))
    if env_override:
        home_joints, posj_source = env_override, "env:ROBOT_HOME_POSJ"
    else:
        home_joints, posj_source = load_firebase_reference_posj()

    rclpy.init(args=args)
    node = Node("robot_home", namespace=ROBOT_ID)
    log = node.get_logger()
    log.info(f"홈 POSJ: {fmt(home_joints)}  ({posj_source})")

    # Pre-flight: motion_node 실행 중이면 DSR API import가 hang할 수 있음.
    # 노드 그래프 query로 사전 감지 후 명확한 안내. (감지가 안 되어도 100% 보장 아님 — 발견은 best-effort)
    try:
        peer_names = [name for name, _ in node.get_node_names_and_namespaces()]
        motion_running = any("robot_motion_node" in n for n in peer_names)
    except Exception:
        motion_running = False
    if motion_running:
        log.warn(
            "⚠ robot_motion_node가 실행 중입니다. DSR API 단일 lock — "
            "다음 단계(DSR import)에서 hang할 수 있음. hang 시 Ctrl+C 후 "
            "launch 종료하고 재시도하세요."
        )

    try:
        import DR_init
        DR_init.__dsr__id = ROBOT_ID
        DR_init.__dsr__model = ROBOT_MODEL
        DR_init.__dsr__node = node
        from DSR_ROBOT2 import (
            posj, movej, mwait, get_current_posj, get_current_posx,
        )
    except Exception as exc:
        log.error(f"DSR API import 실패: {exc}. roboton/virtualon 떠 있는지 확인.")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    # 기대 POSX (Firebase 기준좌표 또는 fallback)
    expected_posx, expected_source = load_firebase_reference_posx()
    log.info(f"기대 POSX: {fmt(expected_posx)}  ({expected_source})")

    # 회복 전 자세 기록
    try:
        cur_j = normalize_pose(get_current_posj())
        cur_x = normalize_pose(get_current_posx())
        if cur_j: log.info(f"현재 J: {fmt(cur_j)}")
        if cur_x: log.info(f"현재 X: {fmt(cur_x)}")
    except Exception as exc:
        log.warning(f"현재 자세 조회 실패 (무시하고 진행): {exc}")

    log.info(f"홈 복귀 시작 → posj{fmt(home_joints)}  vel={VEL}  acc={ACC}")

    try:
        movej(posj(home_joints), vel=VEL, acc=ACC)
        mwait()
    except Exception as exc:
        log.error(f"movej 실패: {exc}")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(2)

    # 도달 검증
    try:
        final_j = normalize_pose(get_current_posj())
        final_x = normalize_pose(get_current_posx())
        if final_j: log.info(f"도달 J: {fmt(final_j)}")
        if final_x:
            log.info(f"도달 X: {fmt(final_x)}")
            # XYZ diff 비교 — calibration / TCP 차이 등 확인
            diffs = [final_x[i] - expected_posx[i] for i in range(6)]
            log.info(f"기대 vs 도달 ΔXYZABC: {fmt(diffs)}")
    except Exception as exc:
        log.warning(f"도달 자세 조회 실패: {exc}")

    # 그리퍼 open — pick으로 객체 보유한 채 호출됐을 때 기준좌표에서 release.
    # 잡은 게 없으면 무해하게 빈 open. ROBOT_HOME_OPEN_GRIPPER=0 시 skip.
    if OPEN_GRIPPER_AT_HOME:
        gripper, gripper_error = load_gripper()
        if gripper_error:
            log.warning(f"gripper open skip — {gripper_error}")
        else:
            try:
                gripper.open_gripper()
                log.info("그리퍼 open 완료.")
            except Exception as exc:
                log.warning(f"그리퍼 open 실패 (무시하고 진행): {exc}")

    log.info("홈 복귀 완료.")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
