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


def perform_task():
    from DSR_ROBOT2 import posx, posj, movej, movel, set_ref_coord, DR_BASE, wait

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

    F = posx([364,-235,250,160.13,180,-109.87])
    G = posj([147.66, -9.39, -87.21, -0.07, -83.41,-121.94])
    H = posx([364,-260,150,90,107.68,180])

    print("F: 팥 위치로 이동")
    movel(F, vel=VELOCITY, acc=ACC)
    wait(1)

    print("G: 스푼 팥 넣기")
    movej(G, vel=VELOCITY, acc=ACC)
    wait(1)

    print("H: 팥 퍼기")
    movel(H, vel=VELOCITY/2, acc=ACC/2)
    wait(1)


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("redbean_scoop", namespace=ROBOT_ID)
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