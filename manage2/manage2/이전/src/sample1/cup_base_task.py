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


# 디지털 I/O 비연결 환경 — modbus_griper_test.py 의 RG 클래스를
# 사용하는 manage2/gripper_modbus 모듈로 그리퍼 제어 통합.
# 호출 시그니처는 기존과 동일하게 유지 (set_do, get_di 인자는 무시).
import os, sys
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')))
from gripper_modbus import gripper_open, gripper_close  # noqa: F401


def print_status(step_name, get_current_posj, get_current_posx):
    print("\n==============================")
    print("현재 동작 :", step_name)
    print("현재 조인트 좌표 :", get_current_posj())
    print("현재 태스크 좌표 :", get_current_posx())
    print("==============================\n")


NODE_NAME = "cup_base_task"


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

    READY       = posj([180, 0, -90, 0, -90, 0])
    CUP_PRE     = posj([187.95, -24.17, -68.39, 4.96, -119.54, -80.85])
    CUP_PICK    = posx([344.38, 70.07, 40, 180, 147.53, -90.4])
    CUP_LIFT    = posx([344.38, 70.07, 57.33, 180, 147.53, -90.4])

    movej(READY, vel=VELOCITY, acc=ACC)
    print_status("준비 자세", get_current_posj, get_current_posx)
    wait(0.5)

    movej(CUP_PRE, vel=VELOCITY, acc=ACC)
    print_status("컵 잡기 전 자세", get_current_posj, get_current_posx)
    wait(0.5)

    success = gripper_open()
    if success:
        print("그리퍼 열기 완료")
    else:
        print("그리퍼 열기 신호 확인 실패")
    print_status("그리퍼 열기", get_current_posj, get_current_posx)
    wait(0.5)

    movel(CUP_PICK, vel=VELOCITY, acc=ACC)
    print_status("컵 위치로 이동", get_current_posj, get_current_posx)
    wait(0.5)

    success = gripper_close()
    if success:
        print("그리퍼 닫기 완료 - 컵 잡기 성공")
    else:
        print("그리퍼 닫기 신호 확인 실패")
    print_status("그리퍼 닫기 - 컵 잡기", get_current_posj, get_current_posx)
    wait(0.5)

    movel(CUP_LIFT, vel=VELOCITY, acc=ACC)
    print_status("컵 들어올리기 (Z=57.33)", get_current_posj, get_current_posx)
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
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(0)


if __name__ == "__main__":
    main()
