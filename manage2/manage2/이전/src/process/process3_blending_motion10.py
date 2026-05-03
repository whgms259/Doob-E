import time
import sys
import rclpy
import DR_init

ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL  = "Tool Weight"
ROBOT_TCP   = "GripperDA_v1"

DR_init.__dsr__id    = ROBOT_ID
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
    print(f"ROBOT_TCP: {get_tcp()}, ROBOT_TOOL: {get_tool()}")
    print(f"ROBOT_MODE: {get_robot_mode()}")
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


def perform_task():
    from DSR_ROBOT2 import (
        movej,
        movel,
        movec,
        set_ref_coord,
        DR_BASE,
        DR_MV_MOD_ABS,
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

    velx_ready  = [16, 10]
    accx_ready  = [33, 20]
    velx_circle = [134, 84]
    accx_circle = [277, 168]
    # 반지름 ~80.5mm, 반원 호 길이 ~253mm → t ≈ 3.5s
    t_circle    = 3.5

    J_START    = [180, 0, -90, 0, -90, 0]
    P_APPROACH = [193.59, 225.82, 300.0, 92.71, -178.58, -88.07]

    # 세 점 (원운동 웨이포인트)
    # 원 중심 (274.01, 223.28), R≈80.46
    # 반시계 방향 순서: P1(178°) → P3(269°) → P2(365°) → P_MID(91°) → P1(538°)
    P1 = [193.59, 225.82, 210.0, 92.71, -178.58, -88.07]
    P2 = [354.20, 229.94, 210.0, 74.93, -178.79, -105.84]
    P3 = [272.51, 142.14, 210.0, 81.99, -178.89, -98.79]

    # P2→P1 구간 반원 중간점 (약 91° 방향)
    # X = 274.01 + 80.46*cos(91.47°) ≈ 271.94
    # Y = 223.28 + 80.46*sin(91.47°) ≈ 303.71
    P_MID = [271.94, 303.71, 210.0, 83.82, -178.69, -96.96]

    # 1) 출발 위치
    movej(J_START, v=32, a=66)
    print_status("출발 위치로 이동", get_current_posj, get_current_posx)
    wait(0.5)

    # 2) 그리퍼 열기
    if gripper_open():
        print("그리퍼 열기 완료")
    else:
        print("그리퍼 열기 신호 확인 실패")
    print_status("그리퍼 열기", get_current_posj, get_current_posx)
    wait(0.5)

    # 3) 접근 위치로 이동
    movel(P_APPROACH, velx_ready, accx_ready, ref=DR_BASE, mod=DR_MV_MOD_ABS)
    print_status("접근 위치로 이동", get_current_posj, get_current_posx)
    wait(0.5)

    # 4) 원 시작점으로 하강
    movel(P1, velx_ready, accx_ready, ref=DR_BASE, mod=DR_MV_MOD_ABS)
    print_status("원 시작점으로 하강", get_current_posj, get_current_posx)
    wait(0.5)

    # 5) 그리퍼 닫기
    if gripper_close():
        print("그리퍼 닫기 완료")
    else:
        print("그리퍼 닫기 신호 확인 실패")
    print_status("그리퍼 닫기", get_current_posj, get_current_posx)
    wait(0.5)

    # 6) 원운동 3회 (반시계 방향: P1→P3→P2→P_MID→P1)
    print("원운동 시작 (3회)")
    for _ in range(3):
        movec(pos1=P3,    pos2=P2,  v=velx_circle, a=accx_circle, t=t_circle, ref=DR_BASE, mod=DR_MV_MOD_ABS, r=5.0)
        movec(pos1=P_MID, pos2=P1,  v=velx_circle, a=accx_circle, t=t_circle, ref=DR_BASE, mod=DR_MV_MOD_ABS, r=5.0)
    print("원운동 완료")

    # 7) 그리퍼 열기
    if gripper_open():
        print("그리퍼 열기 완료")
    else:
        print("그리퍼 열기 신호 확인 실패")
    print_status("그리퍼 열기", get_current_posj, get_current_posx)
    wait(0.5)

    # 8) 출발 위치로 복귀
    movej(J_START, v=16, a=33)
    print_status("출발 위치로 복귀", get_current_posj, get_current_posx)


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("blending_task", namespace=ROBOT_ID)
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
