import time
import rclpy
import DR_init

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA_v1"

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL


# === gripper_modbus import (디지털 I/O 비연결 — Modbus TCP 사용) ===
import os as _os, sys as _sys
_sys.path.insert(0, _os.path.abspath(_os.path.join(_os.path.dirname(__file__), '..', '..')))
import gripper_modbus as _gm
# === end gripper_modbus import ===


VELOCITY = 80
ACC = 50


def initialize_robot():
    from DSR_ROBOT2 import (
        set_tool, set_tcp,
        ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS,
        set_robot_mode,
    )
    set_robot_mode(ROBOT_MODE_MANUAL)
    time.sleep(0.5)
    set_tool(ROBOT_TOOL)
    set_tcp(ROBOT_TCP)
    time.sleep(0.5)
    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    time.sleep(2.0)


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


def gripper_close(*_args, **_kwargs):
    return _gm.gripper_close(*_args, **_kwargs)

def gripper_set_spoon_width(*_args, **_kwargs):
    return _gm.gripper_set_spoon_width(*_args, **_kwargs)

def perform_task():
    from DSR_ROBOT2 import (
        posx,
        movel,
        set_ref_coord,
        DR_BASE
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

    # 1. 스푼 위치로 접근
    SPOON_APPROACH = posx([512.17, 254.92, 230, 180, 180, 0])

    # 2. 스푼 위치로 진입
    SPOON_PICK = posx([512.17, 254.92, 140.43, 180, 180, 0])

    # 3. 스푼 들어올리기 1
    SPOON_LIFT_1 = posx([512.17, 254.92, 230, 180, 180, 0])

    # 4. 스푼 들어올리기 2
    SPOON_LIFT_2 = posx([498.62, 254.92, 320, 180, 180, 0])

    print("1. 스푼 위치로 접근")
    movel(SPOON_APPROACH, vel=VELOCITY, acc=ACC)
    time.sleep(1)

    print("2. 그리퍼 너비 조정 (스푼 거치용, 41mm)")
    if not gripper_set_spoon_width():
        print("그리퍼 너비 조정 실패")
        return
    time.sleep(1)

    print("3. 스푼 위치로 진입")
    movel(SPOON_PICK, vel=VELOCITY, acc=ACC)
    time.sleep(1)

    print("4. 그리퍼 닫기")
    if not gripper_close():
        print("그리퍼 닫기 실패")
        return
    time.sleep(1)

    print("5. 스푼 들어올리기 1")
    movel(SPOON_LIFT_1, vel=VELOCITY, acc=ACC)
    time.sleep(1)

    print("6. 스푼 들어올리기 2")
    movel(SPOON_LIFT_2, vel=VELOCITY, acc=ACC)
    time.sleep(1)

    print("작업 완료")


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("scoop_h_fruit", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    try:
        initialize_robot()
        perform_task()

    except KeyboardInterrupt:
        print("\n중단됨")
    except Exception as e:
        print(f"에러 발생: {e}")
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
