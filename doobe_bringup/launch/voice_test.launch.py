"""Voice test launch — wake_word + stt + vision + target_selector + web_bridge.

Robot motion nodes (robot_action_node / robot_sort_node) are NOT included —
this is meant to layer on top of an existing doobe_gazebo.launch.py session
(or real-robot launch) so the full voice → vision → command → motion pipeline
can be exercised against already-running robot nodes.

Use cases:
  - End-to-end voice command: "두비야 빨간 볼트 잡아줘" → vision matches → pick
  - STOP via voice: "두비야 멈춰" while motion is running

Required env (set by user before launch):
  ROBOT_WAKE_WORD_DEVICE  — mic ALSA index (e.g., 6 for C270)

Auto-injected here (resolved from this launch file's location, same realpath
trick doobe_bringup/launch/all.launch.py uses for robot_web_dir, with a
workspace-root fallback for cases where colcon installs launch files as
plain copies instead of symlinks):
  ROBOT_STT_ENV_FILE      — absolute path to stt_node/stt_node/.env (secret,
                            not packaged in install/)
  ROBOT_WAKE_WORD_MODEL   — absolute path to wake_word_node/wake_word_node/
                            models/doobE.pkl
  ROBOT_YOLO_MODEL        — absolute path to vision_node/vision_node/
                            models/best.pt (53MB, *.pt gitignored, not packaged
                            in install/ — same packaging quirk as doobE.pkl)
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node


def _src_neighbor(*parts: str) -> str:
    """Build an absolute path inside the workspace src/ tree.

    Two cases handled:
    1. ``install/.../launch/voice_test.launch.py`` is a symlink into ``src/``
       (typical first --symlink-install). realpath follows the chain to src,
       then ../../<parts> reaches sibling packages under src/.
    2. setuptools sometimes installs launch files as plain copies (observed
       after a partial rebuild). realpath stays inside install/, so the
       chain breaks. Fallback: walk up from install/<pkg>/share/<pkg>/launch
       four levels to the workspace root, then descend into src/.
    """
    here = os.path.dirname(os.path.realpath(__file__))
    primary = os.path.abspath(os.path.join(here, "..", "..", *parts))
    if os.path.exists(primary):
        return primary
    # Fallback: install/<pkg>/share/<pkg>/launch → workspace root → src/<parts>
    ws_root = os.path.abspath(os.path.join(here, "..", "..", "..", ".."))
    return os.path.abspath(os.path.join(ws_root, "src", *parts))


def generate_launch_description():
    stt_env_file = os.environ.get(
        "ROBOT_STT_ENV_FILE",
        _src_neighbor("stt_node", "stt_node", ".env"),
    )
    wake_word_model = os.environ.get(
        "ROBOT_WAKE_WORD_MODEL",
        _src_neighbor("wake_word_node", "wake_word_node", "models", "doobE.pkl"),
    )
    yolo_model = os.environ.get(
        "ROBOT_YOLO_MODEL",
        _src_neighbor("vision_node", "vision_node", "models", "best.pt"),
    )

    return LaunchDescription([
        Node(
            package="wake_word_node",
            executable="wake_word_node",
            name="wake_word_node",
            output="screen",
            additional_env={"ROBOT_WAKE_WORD_MODEL": wake_word_model},
        ),
        Node(
            package="stt_node",
            executable="stt_node",
            name="stt_node",
            output="screen",
            additional_env={"ROBOT_STT_ENV_FILE": stt_env_file},
        ),
        Node(
            package="vision_node",
            executable="vision_node",
            name="vision_node",
            output="screen",
            additional_env={"ROBOT_YOLO_MODEL": yolo_model},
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
