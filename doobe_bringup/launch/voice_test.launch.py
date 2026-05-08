"""Voice test launch — wake_word + stt + target_selector + web_bridge.

Robot motion nodes (robot_action_node / robot_sort_node) are NOT included —
this is meant to layer on top of an existing doobe_gazebo.launch.py session
(or real-robot launch) so voice → command pipeline can be exercised against
already-running robot nodes.

Use case: STOP via voice ("두비야 멈춰") while doobe_gazebo is running.

Vision is also excluded — voice STOP doesn't need vision. If you need
target matching against camera, add vision_node separately or use all.launch.py.

Required env (set by user before launch):
  ROBOT_WAKE_WORD_DEVICE  — mic ALSA index (e.g., 6 for C270)

Auto-injected here (resolved from this launch file's location, same realpath
trick doobe_bringup/launch/all.launch.py uses for robot_web_dir):
  ROBOT_STT_ENV_FILE      — absolute path to stt_node/stt_node/.env (secret,
                            not packaged in install/)
  ROBOT_WAKE_WORD_MODEL   — absolute path to wake_word_node/wake_word_node/
                            models/doobE.pkl. ament_python's package_data
                            handling is unreliable for this kind of bundled
                            artifact, so we point at src/ explicitly.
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
