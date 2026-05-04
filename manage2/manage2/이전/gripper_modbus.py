"""gripper_modbus.py — OnRobot RG2 그리퍼 Modbus TCP 제어 헬퍼

기존 코드의 set_digital_output / set_tool_digital_output / get_digital_input 기반
그리퍼 제어를 모두 이 모듈로 통합한다. 디지털 I/O 가 연결되지 않은 환경에서
modbus_griper_test.py 의 RG 클래스 패턴(open_gripper / close_gripper / move_gripper)을
사용해 Modbus TCP 로 직접 그리퍼를 제어한다.

기존 process / Manage_* 파일들의 헬퍼 함수 시그니처를 그대로 유지하기 위해
모든 함수가 *args, **kwargs 를 무시하도록 만들어졌다. 따라서 호출 코드를
바꾸지 않고도 헬퍼 함수 정의만 본 모듈을 호출하도록 교체하면 된다.

너비 매핑 (RG2: max_width=110mm, 1/10mm 단위 → 0~1100):
  - 완전 열림  : open_gripper()   → max_width
  - 완전 닫힘  : close_gripper()  → 0
  - 거치 너비  : 41 mm  (스푼/집게 거치)
  - 집게 파지  : 25 mm  (집게로 물체 잡기)
  - 집게 유지  : 31 mm  (물체 낙하 후 집게만 유지)
  - 느슨 파지  : 60 mm  (그리퍼 중간)
"""

import os
import time

GRIPPER_NAME     = "rg2"
TOOLCHARGER_IP   = "192.168.1.1"
TOOLCHARGER_PORT = "502"

# ─── 너비 프리셋 (mm) ────────────────────────────────────────────────
WIDTH_TONG_REST   = 41   # 집게/스푼 거치
WIDTH_TONG_GRIP   = 25   # 집게로 물체 파지
WIDTH_TONG_SPREAD = 31   # 물체 낙하 후 집게만 유지
WIDTH_GRIP_LOOSE  = 60   # 그리퍼 중간 너비 (느슨 파지)

# ─── 명령 후 대기 시간 (s) ─────────────────────────────────────────
WAIT_OPEN   = 0.7
WAIT_CLOSE  = 0.7
WAIT_MOVE   = 0.5
WAIT_SPREAD = 1.5

_gripper = None
_init_failed = False


def get_gripper():
    """RG 인스턴스를 lazy-init 으로 반환. 실패 시 None.
    한 번 실패하면 다시 시도하지 않아 process 루프를 막지 않는다."""
    global _gripper, _init_failed
    if _gripper is not None:
        return _gripper
    if _init_failed:
        return None
    try:
        from onrobot import RG
        _gripper = RG(GRIPPER_NAME, TOOLCHARGER_IP, TOOLCHARGER_PORT)
        return _gripper
    except Exception as e:
        print(f"⚠ gripper_modbus: RG 초기화 실패 ({e}) — no-op 모드")
        _init_failed = True
        return None


def _move(width_mm):
    """width_mm 위치로 이동. width_mm = None 이면 완전 열림, <=0 이면 완전 닫힘."""
    g = get_gripper()
    if g is None:
        return False
    try:
        if width_mm is None:
            g.open_gripper()
        elif width_mm <= 0:
            g.close_gripper()
        else:
            # RG2 는 1/10mm 단위. max=1100 (= 110 mm).
            g.move_gripper(int(width_mm * 10))
        return True
    except Exception as e:
        print(f"⚠ gripper_modbus: 이동 실패 ({e})")
        return False


def _notify_grip_state(state):
    """Manager_3dview / Manage_act 의 RViz 애니메이션 동기화용 — Firebase 채널에 기록.
    실패해도 그리퍼 동작 자체는 영향 없음."""
    try:
        import firebase_admin as _fa
        from firebase_admin import credentials as _cr, db as _db
        if not _fa._apps:
            _JSON = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'config', 'serviceAccountKey.json')
            _URL  = 'https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app'
            _fa.initialize_app(_cr.Certificate(_JSON), {'databaseURL': _URL})
        _db.reference('manager_3dview/gripper_cmd').set({
            'state': state,
            'ts': time.strftime('%Y-%m-%d %H:%M:%S.%f'),
        })
    except Exception:
        pass


# ─── 표준 동작 (기존 set_do/get_di 인자는 무시) ─────────────────────
def gripper_open(*_args, **_kwargs):
    """그리퍼 완전 열림 (max_width)."""
    print("🤏 gripper_open (Modbus)")
    ok = _move(None)
    _notify_grip_state('open')
    time.sleep(WAIT_OPEN)
    return ok


def gripper_close(*_args, **_kwargs):
    """그리퍼 완전 닫힘."""
    print("🤏 gripper_close (Modbus)")
    ok = _move(0)
    _notify_grip_state('close')
    time.sleep(WAIT_CLOSE)
    return ok


def gripper_move(width_mm, *_args, **_kwargs):
    """임의 너비 (mm) 로 이동."""
    print(f"🤏 gripper_move width={width_mm}mm (Modbus)")
    ok = _move(width_mm)
    time.sleep(WAIT_MOVE)
    return ok


def gripper_stop(*_args, **_kwargs):
    """현재 위치 유지 — 별도 동작 없음."""
    _notify_grip_state('stop')
    return True


# ─── 변형 (process 파일별 헬퍼와 1:1 매칭) ───────────────────────────
def gripper_open_full(*_args, **_kwargs):
    return gripper_open()


def gripper_set_spoon_width(*_args, **_kwargs):
    """스푼 거치용 41mm 프리셋."""
    return gripper_move(WIDTH_TONG_REST)


def gripper_set_tong_width(*_args, **_kwargs):
    """집게 거치용 41mm 프리셋."""
    return gripper_move(WIDTH_TONG_REST)


def gripper_tong_close(*_args, **_kwargs):
    """집게 완전 닫힘."""
    return gripper_close()


def gripper_tong_release(*_args, **_kwargs):
    """집게 거치용 41mm 너비로 벌림."""
    return gripper_move(WIDTH_TONG_REST)


def gripper_tong_grip(*_args, **_kwargs):
    """집게로 물체 파지 (25 mm)."""
    return gripper_move(WIDTH_TONG_GRIP)


def gripper_tong_spread(*_args, **_kwargs):
    """물체 낙하 후 집게만 유지 (31 mm). 안정화 대기 1.5 s."""
    print(f"🤏 gripper_tong_spread width={WIDTH_TONG_SPREAD}mm (Modbus)")
    ok = _move(WIDTH_TONG_SPREAD)
    time.sleep(WAIT_SPREAD)
    return ok


def gripper_grip_loose(*_args, **_kwargs):
    """중간 너비 60mm — 집게 손잡이 느슨 파지."""
    return gripper_move(WIDTH_GRIP_LOOSE)


def gripper_grip_firm(*_args, **_kwargs):
    """완전 닫힘 — 집게 손잡이 꽉 쥠."""
    return gripper_close()


# ─── 상태 조회 (UI 모니터링용) ───────────────────────────────────────
def get_width_mm():
    """현재 그리퍼 너비 (mm). 읽기 실패 시 None."""
    g = get_gripper()
    if g is None:
        return None
    try:
        return g.get_width()
    except Exception:
        return None


def is_open():
    """대략적 open 상태 — 너비가 절반 이상이면 open 으로 간주."""
    w = get_width_mm()
    if w is None:
        return False
    return w >= 55.0


def is_closed():
    """대략적 close 상태 — 너비가 5mm 미만이면 close 로 간주."""
    w = get_width_mm()
    if w is None:
        return False
    return w < 5.0
