"""DooB-E full system launch — boots all 6 nodes.

Phase 2 통합 검증용. server.py와 동등한 동작을 하는지 비교 가능한 상태로 띄움.

전제조건:
  1. colcon build --symlink-install (워크스페이스 루트에서)
  2. source install/setup.bash
  3. RealSense launch가 별도 터미널에서 실행 중 (camera/* 토픽 publish)
  4. DSR bringup이 별도 터미널에서 실행 중 (실로봇 사용 시)

실행:
  ros2 launch doobe_bringup all.launch.py
  ros2 launch doobe_bringup all.launch.py dry_run:=true execute_pick:=false
  ros2 launch doobe_bringup all.launch.py headless:=true   # 마이크/YOLO 비활성

기본은 보수적: DRY_RUN 켜짐(로봇 안 움직임), pick/sort execution 꺼짐.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _default_robot_web_dir() -> str:
    """Resolve the workspace-relative path to ``robot_web/``.

    With colcon's ``--symlink-install``, ``__file__`` ends up at the install
    location (``install/<pkg>/share/<pkg>/launch/all.launch.py``) which is a
    symlink chain into ``src/doobe_bringup/launch/all.launch.py``. We follow
    the symlinks via ``os.path.realpath`` to reach the actual source dir, then
    walk up two levels to ``src/robot_web``.

    Override via ``ROBOT_WEB_DIR`` env var or the ``robot_web_dir`` launch
    argument when running from a non-symlink build or unusual layout.
    """
    here = os.path.dirname(os.path.realpath(__file__))
    return os.path.abspath(os.path.join(here, "..", "..", "robot_web"))


def generate_launch_description():
    # ---- launch arguments ----
    dry_run = DeclareLaunchArgument(
        "dry_run", default_value="true",
        description="action/sort node 동작을 시뮬레이션 (실 모터 안 움직임)",
    )
    execute_pick = DeclareLaunchArgument(
        "execute_pick", default_value="false",
        description="action_node가 approach 후 실제 pick 동작까지 진행할지",
    )
    execute_sort = DeclareLaunchArgument(
        "execute_sort", default_value="false",
        description="sort_node가 실제 정리 동작까지 진행할지",
    )
    headless = DeclareLaunchArgument(
        "headless", default_value="false",
        description="true면 마이크/YOLO/STT 노드 띄우지 않음 (소프트웨어 통합 검증용)",
    )

    # ---- env propagation for action/sort scripts ----
    dry_run_value = LaunchConfiguration("dry_run")
    execute_pick_value = LaunchConfiguration("execute_pick")
    execute_sort_value = LaunchConfiguration("execute_sort")
    not_headless = UnlessCondition(LaunchConfiguration("headless"))

    # ---- nodes ----
    # 1. wake_word_node (마이크 단독 점유) — headless 모드에서 제외
    wake_word_node = Node(
        package="wake_word_node",
        executable="wake_word_node",
        name="wake_word_node",
        output="screen",
        condition=not_headless,
    )

    # 2. stt_node — wake event 받아 STT + parse
    stt_node = Node(
        package="stt_node",
        executable="stt_node",
        name="stt_node",
        output="screen",
        condition=not_headless,
    )

    # 3. vision_node — RealSense + YOLO
    vision_node = Node(
        package="vision_node",
        executable="vision_node",
        name="vision_node",
        output="screen",
        condition=not_headless,
    )

    # 4. target_selector_node — command×vision 매칭
    target_selector_node = Node(
        package="target_selector_node",
        executable="target_selector_node",
        name="target_selector_node",
        output="screen",
    )

    # 5. web_bridge_node — HTTP UI + APP_STATE + MJPEG
    web_bridge_node = Node(
        package="web_bridge_node",
        executable="web_bridge_node",
        name="web_bridge_node",
        output="screen",
    )

    # 5b. telemetry_node — passive recorder of /system/command + /robot/status
    #     to PostgreSQL. Always runs (no hardware dep). Tolerates DB outages.
    telemetry_node = Node(
        package="telemetry_node",
        executable="telemetry_node",
        name="telemetry_node",
        output="screen",
    )

    # 6. robot_action_node / robot_sort_node — robot_web/ 디렉토리 내 raw 스크립트로 실행.
    #    package.xml이 없어 ros2 run 불가, ExecuteProcess로 직접 호출.
    robot_action = ExecuteProcess(
        cmd=["python3",
             [LaunchConfiguration("robot_web_dir"), "/robot_action_node.py"]],
        output="screen",
        additional_env={
            "ROBOT_ACTION_DRY_RUN": dry_run_value,
            "ROBOT_ENABLE_PICK": execute_pick_value,
        },
    )
    robot_sort = ExecuteProcess(
        cmd=["python3",
             [LaunchConfiguration("robot_web_dir"), "/robot_sort_node.py"]],
        output="screen",
        additional_env={
            "ROBOT_SORT_DRY_RUN": dry_run_value,
            "ROBOT_EXECUTE_SORT": execute_sort_value,
        },
    )

    robot_web_dir = DeclareLaunchArgument(
        "robot_web_dir",
        default_value=os.environ.get("ROBOT_WEB_DIR", _default_robot_web_dir()),
        description="robot_action_node.py / robot_sort_node.py가 있는 디렉토리. "
                    "기본값은 launch 파일 기준 ../../robot_web (symlink-install 가정). "
                    "변경 시 ROBOT_WEB_DIR env 또는 launch arg 사용.",
    )

    return LaunchDescription([
        dry_run, execute_pick, execute_sort, headless, robot_web_dir,
        wake_word_node,
        stt_node,
        vision_node,
        target_selector_node,
        web_bridge_node,
        telemetry_node,
        robot_action,
        robot_sort,
    ])
