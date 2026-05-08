"""Voice test launch — wake_word + stt + target_selector + web_bridge.

Robot motion nodes (robot_action_node / robot_sort_node) are NOT included —
this is meant to layer on top of an existing doobe_gazebo.launch.py session
(or real-robot launch) so voice → command pipeline can be exercised against
already-running robot nodes.

Use case: STOP via voice ("두비야 멈춰") while doobe_gazebo is running.

Vision is also excluded — voice STOP doesn't need vision. If you need
target matching against camera, add vision_node separately or use all.launch.py.

Required env:
  ROBOT_WAKE_WORD_DEVICE  — mic ALSA index (e.g., 6 for C270)
  stt_node/stt_node/.env  — must contain OPENAI_API_KEY=sk-...
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="wake_word_node",
            executable="wake_word_node",
            name="wake_word_node",
            output="screen",
        ),
        Node(
            package="stt_node",
            executable="stt_node",
            name="stt_node",
            output="screen",
        ),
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
    ])
