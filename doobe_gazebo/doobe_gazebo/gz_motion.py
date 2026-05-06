#!/usr/bin/env python3
# v1.3 | 2026.05.06 | 실물 TCP 비교 결과 반영 — LOWER를 너트 그립 높이까지 내림

import math
import time

from std_msgs.msg import Float64MultiArray

_DEG = math.pi / 180.0
# 실물 TCP 측정과 비교한 결과:
#   HOME     → flange z=425 mm  (attach_link z≈234 mm) — 안전 자세
#   APPROACH → flange z=306 mm  (attach_link z≈115 mm) — 너트 위 ~10cm
#   LOWER    → flange z=202 mm  (attach_link z≈12  mm) — 너트와 일치 (그립 위치)
HOME_JOINTS     = [0.0, 0.0,      90*_DEG, 0.0, 90*_DEG, 0.0]
APPROACH_JOINTS = [0.0, 30*_DEG,  70*_DEG, 0.0, 80*_DEG, 0.0]
LOWER_JOINTS    = [0.0, 30*_DEG,  90*_DEG, 0.0, 90*_DEG, 0.0]

_CONTROLLER_TOPIC = "/gz/dsr_position_controller/commands"
_pub = None
_current_joints = list(HOME_JOINTS)  # 마지막으로 명령한 joint 위치 추적


def init(node):
    global _pub
    _pub = node.create_publisher(Float64MultiArray, _CONTROLLER_TOPIC, 10)
    node.get_logger().info(f"gz_motion: publisher → {_CONTROLLER_TOPIC}")


def _send_smooth(target_joints: list, total_time: float = 3.0, steps: int = 60):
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
    _send_smooth(HOME_JOINTS, total_time=3.5, steps=60)


def pick(x_mm: float, y_mm: float, z_mm: float,
         rx: float = 0, ry: float = 180, rz: float = 0) -> None:
    _send_smooth(APPROACH_JOINTS, total_time=3.0, steps=60)
    _send_smooth(LOWER_JOINTS,    total_time=2.5, steps=50)
    time.sleep(0.4)
    _send_smooth(APPROACH_JOINTS, total_time=2.5, steps=50)


def place(destination_key: str) -> None:
    _send_smooth(APPROACH_JOINTS, total_time=3.0, steps=60)
    _send_smooth(LOWER_JOINTS,    total_time=2.0, steps=40)
    time.sleep(0.4)
    _send_smooth(APPROACH_JOINTS, total_time=2.5, steps=50)
