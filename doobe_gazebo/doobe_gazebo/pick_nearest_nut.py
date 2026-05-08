#!/usr/bin/env python3
# v1.0 | 2026.05.06 | 가제보 너트 위치 읽고 가장 가까운 거 robot_action_node에 pick 요청

"""Helper: read current nut positions from gazebo, publish target_candidate
to trigger robot_action_node's full pick sequence (approach → descend → close → lift).

Usage:
    python3 pick_nearest_nut.py            # 가장 reachable한 너트 자동 선택
    python3 pick_nearest_nut.py nut_0      # 특정 너트 지정
"""

import json
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

WORLD       = "doobe"
POSE_TOPIC  = f"/world/{WORLD}/dynamic_pose/info"
PUB_TOPIC   = "/robot/target_candidate"
# robot이 접근하기 좋은 영역 (messy_place 중앙)
PREFERRED_X = 0.46
PREFERRED_Y = 0.05


def main():
    requested_name = sys.argv[1] if len(sys.argv) > 1 else None

    rclpy.init()
    node = Node("pick_nearest_nut")

    nuts = {}
    def on_pose(msg):
        for tf in msg.transforms:
            if tf.child_frame_id.startswith("nut_") or tf.child_frame_id.startswith("bolt_"):
                t = tf.transform.translation
                nuts[tf.child_frame_id] = (t.x, t.y, t.z)

    node.create_subscription(TFMessage, POSE_TOPIC, on_pose, 10)
    pub = node.create_publisher(String, PUB_TOPIC, 10)

    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline and not nuts:
        rclpy.spin_once(node, timeout_sec=0.1)

    if not nuts:
        print(f"[pick] no objects found on {POSE_TOPIC}")
        rclpy.shutdown()
        return 1

    print(f"[pick] discovered {len(nuts)} object(s):")
    for n, (x, y, z) in sorted(nuts.items()):
        print(f"  {n} @ ({x*1000:7.1f}, {y*1000:7.1f}, {z*1000:6.2f}) mm")

    if requested_name:
        if requested_name not in nuts:
            print(f"[pick] '{requested_name}' not in spawned objects")
            rclpy.shutdown()
            return 1
        target_name = requested_name
    else:
        # 도달성이 좋은 영역 중심에 가까운 객체 선택
        target_name = min(
            nuts.keys(),
            key=lambda k: (nuts[k][0] - PREFERRED_X) ** 2 + (nuts[k][1] - PREFERRED_Y) ** 2,
        )

    x_m, y_m, z_m = nuts[target_name]
    x_mm, y_mm, z_mm = x_m * 1000, y_m * 1000, z_m * 1000
    # 너트 두께 ~13mm — base_coords.z는 너트 top 높이로 (그라운드+13)
    target_z_mm = 13.0

    candidate = {
        "object_id": target_name,
        "robot_base_coordinates": {"x": round(x_mm, 1), "y": round(y_mm, 1), "z": target_z_mm},
        "robot_base_unit": "mm",
        "raw_text": f"{target_name} 픽업 (auto-helper)",
    }

    print(f"\n[pick] selected: {target_name}")
    print(f"[pick] target xyz: ({x_mm:.1f}, {y_mm:.1f}, {target_z_mm:.1f}) mm")
    print(f"[pick] publishing {PUB_TOPIC} ...")

    msg = String()
    msg.data = json.dumps(candidate, ensure_ascii=False)
    # publisher의 discovery 시간 잠깐 대기
    time.sleep(0.5)
    pub.publish(msg)
    time.sleep(0.5)

    print(f"[pick] sent. watch gazebo / robot_action_node logs for movel/close/lift.")
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
