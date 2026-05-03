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
        posj,
        posx,
        movej,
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

    # 초기 위치
    J_START = posj([180, 0, -90, 0, -90, 0])

    # scoop_H_fruit 의 2단계 상승 구조를 그대로 역순으로 사용 (간섭물 회피)

    # 높은 안전 위치 (scoop_H_fruit 의 SPOON_LIFT_2 와 동일, x 가 살짝 빠져 있음)
    SPOON_LIFT_2 = posx([498.62, 254.92, 320, 180, 180, 0])

    # 거치대 바로 위 상공 (scoop_H_fruit 의 SPOON_APPROACH/LIFT_1 과 동일)
    SPOON_LIFT_1 = posx([512.17, 254.92, 230, 180, 180, 0])

    # 스푼 놓는 위치 (scoop_H_fruit 의 SPOON_PICK 과 동일)
    SPOON_PLACE = posx([512.17, 254.92, 140.43, 180, 180, 0])

    print("1. 높은 안전 위치로 접근")
    movel(SPOON_LIFT_2, vel=VELOCITY, acc=ACC)
    time.sleep(1)

    print("2. 거치대 상공(바로 위)으로 이동")
    movel(SPOON_LIFT_1, vel=VELOCITY, acc=ACC)
    time.sleep(1)

    print("3. 거치대에 안착 (수직 하강)")
    movel(SPOON_PLACE, vel=VELOCITY, acc=ACC)
    time.sleep(1)

    print("4. 그리퍼 너비 조정 (41mm, 스푼 해제)")
    if not gripper_set_spoon_width():
        print("그리퍼 너비 조정 실패")
        return
    time.sleep(1)

    print("5. 스푼에서 손 떼고 수직 상승")
    movel(SPOON_LIFT_1, vel=VELOCITY, acc=ACC)
    time.sleep(1)

    print("6. x 빠지며 추가 상승 (간섭물 회피)")
    movel(SPOON_LIFT_2, vel=VELOCITY, acc=ACC)
    time.sleep(1)

    print("7. 초기 위치로 복귀")
    movej(J_START, vel=VELOCITY, acc=ACC)
    time.sleep(1)

    print("스푼 되돌리기 작업 완료")


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("scoop_r_fruit", namespace=ROBOT_ID)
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
