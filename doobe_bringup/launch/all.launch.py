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
  ros2 launch doobe_bringup all.launch.py hand_safety:=true    # HAND 감지 안전 정지 켬

기본은 보수적: DRY_RUN 켜짐(로봇 안 움직임), pick/sort execution 꺼짐.
실물 시연 안정성을 위해 HAND 감지 publish와 motion pause는 기본 OFF.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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
    hand_safety = DeclareLaunchArgument(
        "hand_safety", default_value="false",
        description="HAND 감지 안전 정지 토글. true면 vision이 /robot/safety publish, false면 motion 평소대로 진행",
    )
    motion_safety = DeclareLaunchArgument(
        "motion_safety", default_value="false",
        description="true면 safety_pause_node가 /robot/safety를 Doosan move_pause/resume으로 반영",
    )

    # ---- env propagation for action/sort scripts ----
    dry_run_value = LaunchConfiguration("dry_run")
    execute_pick_value = LaunchConfiguration("execute_pick")
    execute_sort_value = LaunchConfiguration("execute_sort")
    hand_safety_value = LaunchConfiguration("hand_safety")
    motion_safety_value = LaunchConfiguration("motion_safety")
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
        additional_env={
            "ROBOT_HAND_SAFETY_ENABLED": hand_safety_value,
        },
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

    # 5b. telemetry_node — passive recorder of doobE topics to PostgreSQL.
    #     Always runs (no hardware dep). Tolerates DB outages.
    telemetry_node = Node(
        package="telemetry_node",
        executable="telemetry_node",
        name="telemetry_node",
        output="screen",
    )

    # 6. robot_motion_node — 단일 motion 노드 (pick + sort 통합)
    #    /robot/target_candidate (단발) + /robot/sort_task (배치) 모두 구독
    robot_motion = Node(
        package="robot_motion_node",
        executable="robot_motion_node",
        name="robot_motion_node",
        output="screen",
        additional_env={
            "ROBOT_MOTION_DRY_RUN": dry_run_value,
            "ROBOT_ENABLE_PICK": execute_pick_value,
            "ROBOT_EXECUTE_SORT": execute_sort_value,
            # Immediate HAND pause is owned by safety_pause_node.
            # Keep robot_motion_node's old step-bound pause disabled to avoid
            # trapping the synchronous movel/mwait flow in a second pause loop.
            "ROBOT_MOTION_SAFETY_ENABLED": "false",
        },
    )

    # 6b. safety_pause_node — HAND 감지 즉시 Doosan move_pause/resume 서비스 호출.
    #     robot_motion_node가 mwait 중이어도 별도 프로세스라 안전 이벤트를 처리할 수 있음.
    safety_pause_node = Node(
        package="robot_motion_node",
        executable="safety_pause_node",
        name="safety_pause_node",
        output="screen",
        condition=IfCondition(motion_safety_value),
    )

    return LaunchDescription([
        dry_run, execute_pick, execute_sort, headless, hand_safety, motion_safety,
        wake_word_node,
        stt_node,
        vision_node,
        target_selector_node,
        web_bridge_node,
        telemetry_node,
        robot_motion,
        safety_pause_node,
    ])
