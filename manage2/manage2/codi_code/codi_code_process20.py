"""codi_code_process20.py — 공정 1·2·22 좌표를 사용한 반복 모션 시퀀스

DB(factory_operations) 의 prosess1, prosess2, prosess22 좌표를 읽어 다음 시퀀스 실행:

    반복문 시작 (process22 의 step_max 만큼, loop_i = 1, 2, …, step_max)
        movel  →  process2 의 step1 좌표
        movel  →  process22 의 step{loop_i} 좌표 (1회 반복마다 1개 step만)
        gripper_close
        movel  →  process2 의 step6 좌표
        movel  →  process1 의 step20 좌표
        gripper_open
    반복문 끝
    movel  →  process2 의 step1 좌표        ← 반복문 종료 후 마지막 이동

좌표 필드: x, y, z, a, b, c (Manage_save 가 저장한 형식)
속도: 각 step 의 vel 값 우선, 없으면 기본 60
그리퍼: gripper_modbus 모듈 사용 (RG2 Modbus TCP)

사용법:
    python3 codi_code_process20.py
"""
import os
import sys
import time

import rclpy
import DR_init
import firebase_admin
from firebase_admin import credentials, db, _apps

# manage2/ 폴더를 sys.path 에 추가 → gripper_modbus 사용 가능
_THIS_DIR    = os.path.dirname(os.path.abspath(__file__))
_MANAGE2_DIR = os.path.abspath(os.path.join(_THIS_DIR, '..'))
if _MANAGE2_DIR not in sys.path:
    sys.path.insert(0, _MANAGE2_DIR)

import gripper_modbus as gm

# ─── 환경 설정 ───────────────────────────────────────────────────────────────
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"
DR_init.__dsr__id    = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

JSON_KEY = os.path.join(_MANAGE2_DIR, 'config', 'serviceAccountKey.json')
DB_URL   = 'https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app'

DEFAULT_VEL = 60.0
DEFAULT_ACC = 60.0


def init_firebase():
    if not _apps:
        if not os.path.exists(JSON_KEY):
            raise FileNotFoundError(f"Firebase 키 없음: {JSON_KEY}")
        firebase_admin.initialize_app(
            credentials.Certificate(JSON_KEY), {'databaseURL': DB_URL})
        print(f"🔥 Firebase 연결 성공")


def normalize_steps(steps_raw):
    """Firebase 자동 list 변환 보정 — list 든 dict 든 {idx_str: data} 로 정규화."""
    if isinstance(steps_raw, list):
        return {str(i): v for i, v in enumerate(steps_raw) if v is not None}
    if isinstance(steps_raw, dict):
        return steps_raw
    return {}


def get_step(p_key, idx):
    """factory_operations/{p_key}/{idx} 한 스텝 읽기."""
    try:
        raw = db.reference(f'factory_operations/{p_key}').get()
    except Exception as e:
        print(f"❌ {p_key} 로드 실패: {e}")
        return None
    steps = normalize_steps(raw)
    return steps.get(str(idx))


def get_max_step(p_key):
    """teaching_config/{p_key}/max_step 읽기. 없으면 0."""
    try:
        info = db.reference(f'teaching_config/{p_key}').get() or {}
        if isinstance(info, dict) and 'max_step' in info:
            return max(0, int(info['max_step']))
    except Exception as e:
        print(f"⚠ {p_key}.max_step 로드 실패: {e}")
    return 0


def to_float(v, default=0.0):
    try:
        return float(v)
    except Exception:
        return default


def step_to_pose_and_vel(step_data):
    """step dict → ([x,y,z,a,b,c], vel).

    환경변수 CODI_VEL_MULT 가 있으면 vel 에 배율 적용.
    codi_code1.py 의 속도 슬라이더(100~400%)가 1.00~4.00 값으로 전달됨.
    안전 범위(0.5~5.0) 밖이면 무시하고 기본 vel 사용.
    """
    if not isinstance(step_data, dict):
        return None, DEFAULT_VEL
    pose = [to_float(step_data.get(c)) for c in ("x", "y", "z", "a", "b", "c")]
    vel = to_float(step_data.get("vel"), DEFAULT_VEL)
    if vel <= 0:
        vel = DEFAULT_VEL
    try:
        mult = float(os.environ.get('CODI_VEL_MULT', '1.0'))
        if 0.5 <= mult <= 5.0:
            vel = vel * mult
    except Exception:
        pass
    return pose, vel


def do_movel(label, p_key, step_num):
    """factory_operations/{p_key}/{db_idx} 의 좌표로 movel.

    step_num 은 사용자 기준(1-indexed) — 화면에 보이는 \"step 1, 2, 3, ...\".
    Manage_save 는 0-indexed (DB 키 '0', '1', '2', ...) 로 저장하므로
    DB 조회 시 step_num - 1 사용.
    """
    from DSR_ROBOT2 import movel, posx, set_ref_coord, DR_BASE
    db_idx = step_num - 1   # 1-indexed → 0-indexed 변환
    step = get_step(p_key, db_idx)
    if not step:
        print(f"❌ {label}: {p_key} step{step_num} (DB idx={db_idx}) 데이터 없음 — 시퀀스 중단")
        # 데이터 없으면 명확히 중단 → 의도한 시퀀스가 어긋난 채 진행되는 것 방지
        raise RuntimeError(
            f"{p_key} step{step_num} (DB idx={db_idx}) 좌표가 DB 에 저장돼 있지 않습니다. "
            f"Manage_save 에서 해당 step 을 저장한 뒤 다시 실행하세요.")
    pose, vel = step_to_pose_and_vel(step)
    print(f"▶ {label}: movel {p_key}/step{step_num} (DB idx={db_idx})  pose={pose}  vel={vel}")
    try:
        set_ref_coord(DR_BASE)
    except Exception:
        pass
    movel(posx(pose), vel=vel, acc=vel)
    print(f"✅ {label} 완료")
    return True


def initialize_robot():
    """로봇 초기화 — 자동 모드 전환."""
    try:
        from DSR_ROBOT2 import set_robot_mode, ROBOT_MODE_AUTONOMOUS
        set_robot_mode(ROBOT_MODE_AUTONOMOUS)
        time.sleep(1.0)
        print("🤖 로봇 자동 모드 전환 완료")
    except Exception as e:
        print(f"⚠ 로봇 모드 전환 실패 (계속 진행): {e}")


def get_existing_step_indices(p_key, max_step):
    """factory_operations/{p_key} 에서 0..max_step-1 중 실제 저장된 db_idx 반환.

    max_step (teaching_config) 와 실제 저장된 데이터 수가 다를 수 있어서
    실행 직전 검증이 필요. 누락된 step 으로 movel 하면 do_movel 이 RuntimeError 를
    raise 하여 시퀀스가 중간에 멈춤 — 사전에 걸러내는 편이 안전.
    """
    try:
        raw = db.reference(f'factory_operations/{p_key}').get()
    except Exception as e:
        print(f"❌ {p_key} 로드 실패: {e}")
        return []
    steps = normalize_steps(raw)
    existing = []
    for i in range(max_step):
        v = steps.get(str(i))
        if isinstance(v, dict) and any(k in v for k in ("x", "y", "z")):
            existing.append(i)
    return existing


def run_sequence():
    """메인 시퀀스 — 사양:
        반복 (loop_i = 1 .. process22.step_max):
            movel  →  process2.step1
            movel  →  process22.step{loop_i}    ← 반복마다 1개 step (i번째 반복 = stepi)
            gripper_close
            movel  →  process2.step6
            movel  →  process1.step20
            gripper_open
        반복 끝
        movel  →  process2.step1   (마지막 복귀)
    """
    p22_max = get_max_step('prosess22')
    if p22_max <= 0:
        print("❌ prosess22 의 max_step 이 0 — Manage_save 에서 max 를 설정하세요")
        return

    # ── DB 사전 검증 ─────────────────────────────────────────────────────
    # max_step 과 실제 저장 수가 다를 수 있음 (사용자 티칭 누락).
    # 누락된 step 으로 movel 하면 RuntimeError → 로봇이 중간에 멈춤.
    existing = get_existing_step_indices('prosess22', p22_max)
    if not existing:
        print(f"❌ prosess22 에 저장된 step 이 0 개 — Manage_save 에서 좌표를 먼저 저장하세요")
        return
    if len(existing) < p22_max:
        missing = sorted(set(range(p22_max)) - set(existing))
        print("=" * 70)
        print(f"⚠ 경고: prosess22 max_step={p22_max} 인데 실제 저장된 step 은 {len(existing)} 개입니다.")
        print(f"   ✅ 실행 가능한 step: {[i+1 for i in existing]}")
        print(f"   ❌ 누락된 step      : {[i+1 for i in missing]}  ← Manage_save 에서 추가 저장 권장")
        print(f"   → 일단 존재하는 step 만 실행합니다 (반복 횟수는 max_step 그대로 {p22_max} 회)")
        print("=" * 70)

    print(f"🚀 반복 횟수 = prosess22.max_step = {p22_max}  ·  step 당 movel 수 = {len(existing)}")
    print("=" * 70)

    for loop_i in range(1, p22_max + 1):
        print(f"\n━━━━━━━━━━━━━━━━━━━━ 반복 {loop_i} / {p22_max} ━━━━━━━━━━━━━━━━━━━━")

        # ① process2 의 step1 (= 인덱스 1)
        do_movel(f"[{loop_i}.①] process2 step1", 'prosess2', 1)

        # ② process22 의 step{loop_i} 만 실행 (반복 i 번째 = step i 만)
        # 사용자 사양: 1번 반복 → step1 좌표, 2번 반복 → step2, … N번 반복 → stepN
        target_db_idx = loop_i - 1   # 1-indexed loop → 0-indexed db
        if target_db_idx in existing:
            do_movel(f"[{loop_i}.②] process22 step{loop_i}", 'prosess22', loop_i)
        else:
            print(f"  (② process22 step{loop_i} DB 미저장 — 건너뜀)")

        # ③ 그리퍼 닫기
        print(f"▶ [{loop_i}.③] 그리퍼 닫기")
        gm.gripper_close()
        print(f"✅ [{loop_i}.③] 그리퍼 닫힘 완료")

        # ④ process2 의 step6 (= 인덱스 6)
        do_movel(f"[{loop_i}.④] process2 step6", 'prosess2', 6)

        # ⑤ process1 의 step20 (= 인덱스 20)
        do_movel(f"[{loop_i}.⑤] process1 step20", 'prosess1', 20)

        # ⑥ 그리퍼 열기
        print(f"▶ [{loop_i}.⑥] 그리퍼 열기")
        gm.gripper_open()
        print(f"✅ [{loop_i}.⑥] 그리퍼 열림 완료")

    # ⑦ 반복 종료 후 — process2.step1 마지막 복귀 이동
    print("\n━━━━━━━━━━━━━━━━━━━━ 반복 종료 → 마지막 복귀 ━━━━━━━━━━━━━━━━━━━━")
    do_movel("[종료] process2 step1 복귀", 'prosess2', 1)

    print("\n" + "=" * 70)
    print(f"🏁 전체 시퀀스 완료 (반복 {p22_max} 회 + 마지막 복귀)")


def main():
    init_firebase()
    rclpy.init()
    node = rclpy.create_node('codi_code_process20', namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    try:
        # DSR2 service client 가 노드 잡을 시간
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(1.0)
        initialize_robot()
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(0.5)

        run_sequence()
    except KeyboardInterrupt:
        print("\n⛔ 사용자 중단")
    except Exception as e:
        print(f"❌ 오류: {e}")
        import traceback
        traceback.print_exc()
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
