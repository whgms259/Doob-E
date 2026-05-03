import time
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


def normalize_angle(angle):
    while angle > 180:
        angle -= 360
    while angle < -180:
        angle += 360
    return angle


def build_robot_api():
    from DSR_ROBOT2 import posx, posj, movej, movel, get_current_posj, get_current_posx, wait

    return {
        "posx": posx,
        "posj": posj,
        "movej": movej,
        "movel": movel,
        "get_current_posj": get_current_posj,
        "get_current_posx": get_current_posx,
        "wait": wait,
    }


def setup_node(node_name):
    rclpy.init()
    node = rclpy.create_node(node_name, namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
    time.sleep(1.0)

    initialize_robot()

    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
    time.sleep(1.0)

    return node


def shutdown_node(node):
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
def cup_pour_action(robot):
    posx = robot["posx"]
    posj = robot["posj"]
    movej = robot["movej"]
    movel = robot["movel"]
    get_current_posj = robot["get_current_posj"]
    wait = robot["wait"]

    # E: 컵 위치
    E = posx([300,-30,150,90,107.68,180])

    NEXT_READY = posx([300,10.46,242.98,90.0,150.44,180])

    print("E: 컵 위치로 이동")
    movel(E, vel=VELOCITY/2, acc=ACC/2)
    print(get_current_posj(), "\n")
    wait(1)

    print("현재 위치에서 6축을 180도 회전")
    cur_j = get_current_posj()

    rot_j = posj([
        cur_j[0],
        cur_j[1],
        cur_j[2],
        cur_j[3],
        cur_j[4],
        normalize_angle(cur_j[5] + 180),
    ])
    movej(rot_j, vel=VELOCITY, acc=ACC)
    print(get_current_posj(), "\n")
    wait(1)

    print("6축을 반대 방향으로 180도 회전하여 원래 자세로 복귀")
    return_j = posj(cur_j)
    movej(return_j, vel=VELOCITY, acc=ACC)
    print(get_current_posj(), "\n")
    wait(1)

    print("스쿱을 되돌리기 준비 위치로 이동")
    movel(NEXT_READY,vel=VELOCITY, acc=ACC)


def main():
    node = None
    try:
        node = setup_node("cup_pour")
        # RG2 TCP/Tool 활성화 — build_robot_api 보다 먼저 실행해서
        # 가상 모드 movel 보정이 적용된 상태로 캡쳐되도록.
        try:
            import os as _os, sys as _sys
            _sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
            from _tcp_setup import setup_rg2_tool_tcp
            setup_rg2_tool_tcp()
        except Exception as _e:
            print(f"⚠️ RG2 TCP setup skip: {_e}")
        robot = build_robot_api()
        cup_pour_action(robot)

    except KeyboardInterrupt:
        print("\nNode interrupted by user. Shutting down...")
    except Exception as e:
        print(f"An unexpected error occurred: {e}")
    finally:
        if node is not None:
            shutdown_node(node)


if __name__ == "__main__":
    main()
