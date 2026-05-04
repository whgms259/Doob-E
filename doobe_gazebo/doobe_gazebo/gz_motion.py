#!/usr/bin/env python3
# v1.0 | 2026.05.04 | Gazebo용 모션 — dsr_position_controller joint position 명령
#
# DRL SDK의 movel/movej 대신 /gz/dsr_position_controller/commands 에
# Float64MultiArray (joint positions, radians) 발행.
# IK 미구현이므로 pick/place는 사전 정의 joint 배열로 접근 동작만 시연.

import math
import time

from std_msgs.msg import Float64MultiArray

# joint [j1..j6] in radians — DRL home (0,0,90,0,90,0)° 기준
_DEG = math.pi / 180.0
HOME_JOINTS    = [0.0, 0.0,  90*_DEG, 0.0, 90*_DEG, 0.0]
APPROACH_JOINTS= [0.0, 20*_DEG, 80*_DEG, 0.0, 80*_DEG, 0.0]  # 테이블 위 접근
LOWER_JOINTS   = [0.0, 30*_DEG, 70*_DEG, 0.0, 80*_DEG, 0.0]  # 낮게 내림

_CONTROLLER_TOPIC = "/gz/dsr_position_controller/commands"
_pub = None


def init(node):
    """gz_task_executor에서 rclpy 노드 초기화 후 호출."""
    global _pub
    _pub = node.create_publisher(Float64MultiArray, _CONTROLLER_TOPIC, 10)
    node.get_logger().info(f"gz_motion: publisher → {_CONTROLLER_TOPIC}")


def _send(joints: list, wait: float = 1.5):
    if _pub is None:
        return
    msg = Float64MultiArray()
    msg.data = [float(j) for j in joints]
    _pub.publish(msg)
    time.sleep(wait)


def go_home():
    _send(HOME_JOINTS, wait=2.0)


def pick(x_mm: float, y_mm: float, z_mm: float,
         rx: float = 0, ry: float = 180, rz: float = 0) -> None:
    """접근 → 하강 → 파지(시뮬레이션) → 복귀."""
    _send(APPROACH_JOINTS, wait=1.5)
    _send(LOWER_JOINTS,    wait=1.0)   # 하강
    time.sleep(0.3)                    # 파지 대기
    _send(APPROACH_JOINTS, wait=1.0)   # 복귀


def place(destination_key: str) -> None:
    """목적지 접근 → 내려놓음(시뮬레이션) → 복귀."""
    _send(APPROACH_JOINTS, wait=1.5)
    _send(LOWER_JOINTS,    wait=0.8)   # 내려놓기
    time.sleep(0.3)
    _send(APPROACH_JOINTS, wait=1.0)
