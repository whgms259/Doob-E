"""Software-only launch — target_selector + web_bridge만.

하드웨어/외부 LLM 호출 없이 토픽 wire 검증용. 사용:

  ros2 launch doobe_bringup software_only.launch.py
  # 별도 터미널에서:
  ros2 run doobe_bringup smoke_test

또는 수동으로 fake 메시지 publish:
  ros2 topic pub /vision/detected_objects std_msgs/String '{...}'
  ros2 topic pub /system/command         std_msgs/String '{...}'
  ros2 topic echo /robot/target_candidate
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="target_selector_node",
            executable="target_selector_node",
            name="target_selector_node",
            output="screen",
        ),
        Node(
            package="web_bridge_node",
            executable="web_bridge_node",
            name="web_bridge_node",
            output="screen",
        ),
        Node(
            package="telemetry_node",
            executable="telemetry_node",
            name="telemetry_node",
            output="screen",
        ),
    ])
