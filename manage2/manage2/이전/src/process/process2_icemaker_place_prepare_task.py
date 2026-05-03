import time
import sys
import rclpy
import DR_init

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA_v1"

VELOCITY = 80
ACC = 50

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



def _notify_grip_state(state):
    """Manager_3dview RViz 애니메이션 동기화 — Firebase 채널에 기록.
    Manager_3dview 가 'manager_3dview/gripper_cmd' 를 폴링해서
    finger joint state + 색 마커를 갱신한다."""
    try:
        import time as _t
        import firebase_admin as _fa
        from firebase_admin import credentials as _cr, db as _db
        if not _fa._apps:
            _JSON = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'config', 'serviceAccountKey.json')
            _URL  = 'https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app'
            _fa.initialize_app(_cr.Certificate(_JSON), {'databaseURL': _URL})
        _db.reference('manager_3dview/gripper_cmd').set({
            'state': state,
            'ts': _t.strftime('%Y-%m-%d %H:%M:%S.%f')
        })
    except Exception:
        pass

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


def gripper_open(*_args, **_kwargs):
    return _gm.gripper_open(*_args, **_kwargs)

def gripper_close(*_args, **_kwargs):
    return _gm.gripper_close(*_args, **_kwargs)

def print_status(step_name, get_current_posj, get_current_posx):
    print("\n==============================")
    print("현재 동작 :", step_name)
    print("현재 조인트 좌표 :", get_current_posj())
    print("현재 태스크 좌표 :", get_current_posx())
    print("==============================\n")

NODE_NAME = "icemaker_place_prepare_task"


def perform_task():
    from DSR_ROBOT2 import (
        posx,
        posj,
        movel,
        movej,
        set_ref_coord,
        DR_BASE,
        get_current_posj,
        get_current_posx,
        wait
)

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

    ICE_APPROACH = posx([270.07, 6.32,    57.33, 83.35, 147.85, -87.15])
    ICE_FRONT    = posx([270.07, 161.57,  57.33, 83.35, 147.85, -87.15])
    ICE_INSERT   = posx([270.07, 161.57,  47,    83.35, 147.85, -87.15])
    ICE_LEAVE    = posx([270.07, 6.32,    57.33, 0,     180,    180   ])

    movel(ICE_APPROACH, vel=VELOCITY, acc=ACC)
    print_status("제빙기 삽입 준비 자세", get_current_posj, get_current_posx)
    wait(0.5)

    movel(ICE_FRONT, vel=VELOCITY, acc=ACC)
    print_status("+Y 이동 - 제빙기 안으로 컵 이동 (Y=161.57)", get_current_posj, get_current_posx)
    wait(0.5)

    movel(ICE_INSERT, vel=VELOCITY, acc=ACC)
    print_status("Z=47 하강 - 컵 내려놓기 위치", get_current_posj, get_current_posx)
    wait(0.5)

    success = gripper_open()
    if success:
        print("그리퍼 열기 완료")
    else:
        print("그리퍼 열기 신호 확인 실패")
    print_status("그리퍼 열기 - 컵 내려놓기", get_current_posj, get_current_posx)
    wait(0.5)

    movel(ICE_LEAVE, vel=VELOCITY, acc=ACC)
    print_status("다음 작업 준비 위치로 이동", get_current_posj, get_current_posx)
    wait(0.5)

def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node(NODE_NAME, namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    try:
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(1.0)

        initialize_robot()

        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(1.0)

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
        sys.exit(0)


if __name__ == "__main__":
    main()

