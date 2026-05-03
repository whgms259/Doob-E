import time
import rclpy
import DR_init

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA_v1"

VELOCITY = 60
ACC = 30

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL


# === gripper_modbus import (디지털 I/O 비연결 — Modbus TCP 사용) ===
import os as _os, sys as _sys
_sys.path.insert(0, _os.path.abspath(_os.path.join(_os.path.dirname(__file__), '..', '..')))
import gripper_modbus as _gm
# === end gripper_modbus import ===



def initialize_robot():
    from DSR_ROBOT2 import (
        set_tool, set_tcp, get_tool, get_tcp,
        ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS,
        get_robot_mode, set_robot_mode
    )

    set_robot_mode(ROBOT_MODE_MANUAL)
    time.sleep(0.5)

    set_tool(ROBOT_TOOL)
    set_tcp(ROBOT_TCP)
    time.sleep(0.5)

    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    time.sleep(2.0)

    print("#" * 50)
    print("Initializing robot with the following settings:")
    print(f"ROBOT_ID: {ROBOT_ID}")
    print(f"ROBOT_MODEL: {ROBOT_MODEL}")
    print(f"ROBOT_TCP: {get_tcp()}")
    print(f"ROBOT_TOOL: {get_tool()}")
    print(f"ROBOT_MODE 0:수동, 1:자동 : {get_robot_mode()}")
    print(f"VELOCITY: {VELOCITY}")
    print(f"ACC: {ACC}")
    print("#" * 50)


_virtual_mode_cache = None
_virtual_mode_cache_time = 0

def _is_virtual_mode():
    """order_config/virtual_mode 를 3초 캐시로 조회. 실패 시 False."""
    global _virtual_mode_cache, _virtual_mode_cache_time
    now = time.time()
    if _virtual_mode_cache is not None and (now - _virtual_mode_cache_time) < 3.0:
        return _virtual_mode_cache
    try:
        import firebase_admin as _fa
        from firebase_admin import credentials as _cr, db as _db
        if not _fa._apps:
            _JSON = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'config', 'serviceAccountKey.json')
            _URL  = 'https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app'
            _fa.initialize_app(_cr.Certificate(_JSON), {'databaseURL': _URL})
        v = _db.reference('order_config/virtual_mode').get()
        _virtual_mode_cache = bool(v)
    except Exception:
        _virtual_mode_cache = False
    _virtual_mode_cache_time = now
    return _virtual_mode_cache


def wait_digital_input(get_fn, index, val, timeout=3):
    # 가상모드(order_config/virtual_mode==True) 이면 DI 확인 스킵 → 항상 성공 반환
    if _is_virtual_mode():
        time.sleep(0.1)
        return True
    deadline = time.time() + timeout
    while time.time() < deadline:
        if get_fn(index) == val:
            return True
        time.sleep(0.05)
    return False


def gripper_tong_grip(*_args, **_kwargs):
    return _gm.gripper_tong_grip(*_args, **_kwargs)

def gripper_tong_spread(*_args, **_kwargs):
    return _gm.gripper_tong_spread(*_args, **_kwargs)

def perform_task():
    from DSR_ROBOT2 import posx, movel, set_ref_coord, DR_BASE, wait
    set_ref_coord(DR_BASE)

    # RG2 TCP/Tool 활성화 — 가상 모드에서 좌표 기준 일치
    try:
        import os as _os, sys as _sys
        _sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
        from _tcp_setup import setup_rg2_tool_tcp
        setup_rg2_tool_tcp()
        # setup_rg2_tool_tcp() 내부에서 가상 모드 시 DSR_ROBOT2.movel 을
        # monkey-patch 하므로, 로컬에 import 한 movel 이름을 새 버전으로 재바인딩.
        try:
            import DSR_ROBOT2 as _dsr2
            movel = _dsr2.movel
        except Exception:
            pass
    except Exception as _e:
        print(f"⚠️ RG2 TCP setup skip: {_e}")

    A = posx([552.08, -195.83, 273.41, 168.09, 179.80, -12.33])
    B = posx([552.09, -195.85, 172.01, 168.26, 179.80, -12.16])
    C = posx([289.42,   54.83, 210, 168.47, 179.80, -11.95])
    D = posx([289.42,   54.83, 192.36, 168.47, 179.80, -11.95])

    print("A: 물체 접근 위치 이동")
    movel(A, vel=VELOCITY, acc=ACC)
    wait(1)

    print("B: 하강")
    movel(B, vel=VELOCITY, acc=ACC)
    wait(1)

    print("집게 오므리기 (물체 파지)")
    if not gripper_tong_grip():
        print("집게 파지 실패")
        return False
    time.sleep(1)

    print("A: 상승 (물체 파지 상태 유지)")
    movel(A, vel=VELOCITY, acc=ACC)
    wait(1)

    print("C: 낙하 위치 준비 이동")
    movel(C, vel=VELOCITY, acc=ACC)
    wait(1)

    print("D: 낙하 위치 이동")
    movel(D, vel=VELOCITY, acc=ACC)
    wait(1)

    print("집게 열기 (물체 낙하)")
    if not gripper_tong_spread():
        print("집게 열기 실패")
        return False
    time.sleep(1)

    print("C: 낙하 후 이동")
    movel(C, vel=VELOCITY, acc=ACC)
    wait(1)

    return True


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("tong_work", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    try:
        initialize_robot()
        perform_task()
    except KeyboardInterrupt:
        print("\nNode interrupted by user. Shutting down...")
    except Exception as e:
        print(f"An unexpected error occurred: {e}")
    finally:
        try:
            if 'node' in dir() and node is not None:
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
