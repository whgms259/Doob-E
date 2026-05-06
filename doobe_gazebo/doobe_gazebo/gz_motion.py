#!/usr/bin/env python3
# v1.1 | 2026.05.06 | 선형 보간으로 급격한 조인트 움직임 완화

import math
import time

from std_msgs.msg import Float64MultiArray

_DEG = math.pi / 180.0
HOME_JOINTS     = [0.0, 0.0,  90*_DEG, 0.0, 90*_DEG, 0.0]
APPROACH_JOINTS = [0.0, 20*_DEG, 80*_DEG, 0.0, 80*_DEG, 0.0]
LOWER_JOINTS    = [0.0, 30*_DEG, 70*_DEG, 0.0, 80*_DEG, 0.0]

_CONTROLLER_TOPIC = "/gz/dsr_position_controller/commands"
_pub = None
_current_joints = list(HOME_JOINTS)  # 마지막으로 명령한 joint 위치 추적


def init(node):
    global _pub
    _pub = node.create_publisher(Float64MultiArray, _CONTROLLER_TOPIC, 10)
    node.get_logger().info(f"gz_motion: publisher → {_CONTROLLER_TOPIC}")


def _send_smooth(target_joints: list, total_time: float = 2.0, steps: int = 40):
    """현재 위치에서 목표 joint 위치까지 선형 보간하여 steps 단계로 부드럽게 이동.

    ForwardCommandController에 한 번에 큰 위치 변화를 보내면 컨트롤러가
    최대 출력으로 돌입해 오버슈트·진동이 생기므로, 작은 스텝을 연속으로 발행한다.
    """
    global _current_joints
    if _pub is None:
        return
    start = list(_current_joints)
    step_sleep = total_time / steps
    for i in range(1, steps + 1):
        t = i / steps
        interp = [s + (g - s) * t for s, g in zip(start, target_joints)]
        msg = Float64MultiArray()
        msg.data = [float(j) for j in interp]
        _pub.publish(msg)
        time.sleep(step_sleep)
    _current_joints = list(target_joints)


def go_home():
    _send_smooth(HOME_JOINTS, total_time=2.5, steps=40)


def pick(x_mm: float, y_mm: float, z_mm: float,
         rx: float = 0, ry: float = 180, rz: float = 0) -> None:
    _send_smooth(APPROACH_JOINTS, total_time=2.0, steps=40)
    _send_smooth(LOWER_JOINTS,    total_time=1.5, steps=30)
    time.sleep(0.4)
    _send_smooth(APPROACH_JOINTS, total_time=1.5, steps=30)


def place(destination_key: str) -> None:
    _send_smooth(APPROACH_JOINTS, total_time=2.0, steps=40)
    _send_smooth(LOWER_JOINTS,    total_time=1.2, steps=25)
    time.sleep(0.4)
    _send_smooth(APPROACH_JOINTS, total_time=1.5, steps=30)
