import time
import rclpy
import DR_init

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_TOOL = "Tool Weight"
ROBOT_TCP = "GripperDA_v1"
VELOCITY = 30
ACCELERATION = 15

# 그리퍼 tool digital output 인덱스 (실제 하드웨어에 맞게 조정)
GRIP_CLOSE_DO = 1
GRIP_OPEN_DO = 2

# 그리퍼 동작 시간 (단위: s)
# - OPEN: 완전 개방까지 기다리는 시간
# - LOOSE_PULSE: close DO를 잠깐만 인가 → 중간 너비에서 정지 (집게 손잡이 느슨 파지)
# - FIRM: close DO 지속 인가 → 완전 폐쇄 (집게로 물체를 꽉 쥠)
GRIP_OPEN_WAIT = 0.7
GRIP_LOOSE_PULSE = 0.25
GRIP_LOOSE_SETTLE = 0.3
GRIP_FIRM_WAIT = 0.7

# 태스크(Tool) Z축 하강/상승 거리 (mm)
TONG_DESCENT_MM = 80           # 집게 손잡이까지 하강 깊이
OBJECT_DESCENT_MM = 40          # 장식 위에서 집게 끝까지 추가 하강 깊이
PLACE_DESCENT_MM = 30           # 장식을 컵 위에서 내려놓을 때 하강 깊이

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
        get_robot_mode, set_robot_mode,
    )

    set_robot_mode(ROBOT_MODE_MANUAL)
    time.sleep(0.5)
    set_tool(ROBOT_TOOL)
    set_tcp(ROBOT_TCP)
    time.sleep(0.5)
    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    time.sleep(2.0)

    print(f"ROBOT_TCP: {get_tcp()}")
    print(f"ROBOT_TOOL: {get_tool()}")
    print(f"ROBOT_MODE: {get_robot_mode()}")


def extract_pos_only(data):
    if isinstance(data, (list, tuple)):
        if len(data) > 0 and isinstance(data[0], (list, tuple)):
            return data[0]
    return data


def print_status(get_current_posj, get_current_posx, step_name):
    print("\n==============================")
    print("현재 동작 :", step_name)
    print("현재 조인트 좌표 :", extract_pos_only(get_current_posj()))
    print("현재 태스크 좌표 :", extract_pos_only(get_current_posx()))
    print("==============================\n")


def gripper_open(*_args, **_kwargs):
    return _gm.gripper_open(*_args, **_kwargs)

def gripper_grip_loose(*_args, **_kwargs):
    return _gm.gripper_grip_loose(*_args, **_kwargs)

def gripper_grip_firm(*_args, **_kwargs):
    return _gm.gripper_grip_firm(*_args, **_kwargs)

def perform_task():
    from DSR_ROBOT2 import (
        posx,
        posj,
        movej,
        movel,
        set_ref_coord,
        DR_BASE,
        get_current_posj,
        get_current_posx,
        wait,
        ON,
        OFF
)

    set_ref_coord(DR_BASE)

    # 각 위치에서 High(접근/상승 포즈)와 Low(파지 포즈)를 절대좌표로 명시.
    # High ↔ Low 는 x, y, orientation 모두 동일, Z 값만 차이 → Base Z축 순수 수직 이동이 보장됨.

    # TODO: 직접교시로 채울 자리
    J_START = posj([180, 0, -90, 0, -90, 0])

    # 그리퍼가 정확히 수직 아래(base -Z)를 향하도록 Euler ZYZ B=180.
    # A/C는 tool Z축(=base -Z) 중심 회전이므로 그리퍼 손가락의 닫힘축을 결정.
    # [0, 180, 0]  → 그리퍼 닫힘축 = base Y축
    # [0, 180, 90] → 그리퍼 닫힘축 = base X축
    # 집게 손잡이가 벌어지는 방향에 맞춰 C값(마지막)만 0/90 중 하나로 선택.
    GRIPPER_OR = [0, 180, 0]

    # --- 집게 걸이 위치 --- TODO: 직접교시로 채울 자리
    TONGS_X, TONGS_Y = 395, -110
    TONGS_HIGH = posx([TONGS_X, TONGS_Y, 300, *GRIPPER_OR])
    TONGS_LOW  = posx([TONGS_X, TONGS_Y, 300 - TONG_DESCENT_MM, *GRIPPER_OR])

    # --- 장식 위치 --- TODO: 직접교시로 채울 자리
    DECO_X, DECO_Y = 500, -110
    DECO_HIGH = posx([DECO_X, DECO_Y, 300, *GRIPPER_OR])
    DECO_LOW  = posx([DECO_X, DECO_Y, 300 - OBJECT_DESCENT_MM, *GRIPPER_OR])

    # --- 컵 위치 --- TODO: 직접교시로 채울 자리
    CUP_X, CUP_Y = 300, -50
    CUP_HIGH = posx([CUP_X, CUP_Y, 300, *GRIPPER_OR])
    CUP_LOW  = posx([CUP_X, CUP_Y, 300 - PLACE_DESCENT_MM, *GRIPPER_OR])

    # ──────────── 초기화 ────────────
    movej(J_START, vel=VELOCITY, acc=ACCELERATION)
    gripper_open()
    print_status(get_current_posj, get_current_posx, "초기 자세 + 그리퍼 오픈")

    # ──────────── 1) 집게 집기 ────────────
    # 집게는 어딘가에 걸려있음. Base Z축으로 수직 하강하여 적당한 너비로 잡고 수직 상승.
    movel(TONGS_HIGH, vel=VELOCITY, acc=ACCELERATION)
    print_status(get_current_posj, get_current_posx, "[1] 집게 상단 접근")

    movel(TONGS_LOW, vel=VELOCITY, acc=ACCELERATION)
    print_status(get_current_posj, get_current_posx, "[1] Base Z축 하강 - 집게 손잡이 도달")

    gripper_grip_loose()
    print_status(get_current_posj, get_current_posx, "[1] 집게 느슨히 파지 (적당한 너비)")

    movel(TONGS_HIGH, vel=VELOCITY, acc=ACCELERATION)
    print_status(get_current_posj, get_current_posx, "[1] Base Z축 상승 - 집게 들어올림 완료")

    # ──────────── 2) 장식 집기 ────────────
    # 느슨히 집게를 쥔 상태로 장식 위로 이동 → 수직 하강 → 그리퍼를 더 닫아 집게로 장식 파지
    movel(DECO_HIGH, vel=VELOCITY, acc=ACCELERATION)
    print_status(get_current_posj, get_current_posx, "[2] 장식 상단 이동")

    movel(DECO_LOW, vel=VELOCITY, acc=ACCELERATION)
    print_status(get_current_posj, get_current_posx, "[2] Base Z축 하강 - 장식 접근")

    gripper_grip_firm()
    print_status(get_current_posj, get_current_posx, "[2] 그리퍼 추가 폐쇄 - 집게로 장식 파지")

    movel(DECO_HIGH, vel=VELOCITY, acc=ACCELERATION)
    print_status(get_current_posj, get_current_posx, "[2] Base Z축 상승 - 장식 픽업 완료")

    # ──────────── 3) 장식 컵에 올리기 ────────────
    movel(CUP_HIGH, vel=VELOCITY, acc=ACCELERATION)
    print_status(get_current_posj, get_current_posx, "[3] 컵 상단 이동")

    movel(CUP_LOW, vel=VELOCITY, acc=ACCELERATION)
    print_status(get_current_posj, get_current_posx, "[3] Base Z축 하강 - 컵 위 배치 위치")

    # 그리퍼를 느슨 상태로 복귀 → 집게가 벌어져 장식을 컵 위에 내려놓음
    gripper_grip_loose()
    print_status(get_current_posj, get_current_posx, "[3] 집게 느슨화 - 장식 컵에 올려짐")
    wait(0.3)

    movel(CUP_HIGH, vel=VELOCITY, acc=ACCELERATION)
    print_status(get_current_posj, get_current_posx, "[3] Base Z축 상승 - 장식 배치 완료")

    # ──────────── 4) 집게 원위치 ────────────
    # 집게는 여전히 느슨히 쥔 상태. 처음 걸려있던 위치 상단 → 수직 하강 → 그리퍼 오픈 → 수직 상승
    movel(TONGS_HIGH, vel=VELOCITY, acc=ACCELERATION)
    print_status(get_current_posj, get_current_posx, "[4] 집게 원위치 상단 이동")

    movel(TONGS_LOW, vel=VELOCITY, acc=ACCELERATION)
    print_status(get_current_posj, get_current_posx, "[4] Base Z축 하강 - 집게 걸이 위치")

    gripper_open()
    print_status(get_current_posj, get_current_posx, "[4] 그리퍼 오픈 - 집게 원위치 복귀")

    movel(TONGS_HIGH, vel=VELOCITY, acc=ACCELERATION)
    print_status(get_current_posj, get_current_posx, "[4] Base Z축 상승 - 집게 내려놓기 완료")

    movej(J_START, vel=VELOCITY, acc=ACCELERATION)
    print_status(get_current_posj, get_current_posx, "초기 자세 복귀")


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("tongs_grip_only", namespace=ROBOT_ID)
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
if __name__ == "__main__":
    main()
