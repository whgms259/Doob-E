# v1.7 | 2026.05.06 17:07 | place 시퀀스 sim 기본값 추가 (drop zone (300, -200, 30) mm)

import os
import sys

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


WORLD_NAME = 'doobe'
# spawn_objects.launch.py에 전달하는 값과 일치해야 함
NUM_BOLTS = 0
NUM_NUTS  = 3


def generate_launch_description():
    # 1. M0609 + doobe.sdf + depth camera bridge
    dsr_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare('dsr_gazebo2'), '/launch/dsr_gazebo.launch.py'
        ]),
        launch_arguments={
            'model':   'm0609',
            'color':   'white',
            'gui':     'false',
            'gripper': 'rg2',
            'x': '0', 'y': '0', 'z': '0',
            'R': '0', 'P': '0', 'Y': '0',
        }.items(),
    )

    # 2. 볼트/너트 오브젝트 스폰 (Gazebo 안정화 후 3초 대기)
    spawn_objects = TimerAction(
        period=3.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    FindPackageShare('dsr_gazebo2'), '/launch/spawn_objects.launch.py'
                ]),
                launch_arguments={
                    'num_bolts': '0',
                    'num_nuts':  '3',
                }.items(),
            )
        ],
    )

    # 3. Gazebo 토픽 → robot_web 기대 토픽 relay + depth 단위 변환
    #    (color/depth/camera_info 모두 /camera/camera/... 로 중계)
    gz_camera_relay = Node(
        package='doobe_gazebo',
        executable='gz_camera_relay',
        name='gz_camera_relay',
        output='log',
    )

    # 4. robot_action_node (Phase 3: SIM_MODE=gazebo로 실물과 동일 코드 실행)
    #    /robot/target_candidate 수신 → sim_dsr_shim.movel(IK) → sim_gripper → /robot/status
    robot_action_node = ExecuteProcess(
        cmd=[
            sys.executable,
            os.path.expanduser('~/doobE/src/robot_web/robot_action_node.py'),
        ],
        additional_env={
            'ROBOT_SIM_MODE':            'gazebo',
            'ROBOT_ACTION_DRY_RUN':      '0',  # 실제 모션 실행
            'ROBOT_ENABLE_PICK':         '1',  # 풀 pick 사이클
            # 시뮬용 pick offset:
            #  - attach_link는 fingertip보다 15mm 위
            #  - IK settle 오차 ~11mm + 물리 진동 마진까지 고려
            #  - PICK_Z_OFFSET_MM=15 → attach_link target z=28mm (너트 top 13mm + 15)
            #    → fingertip target z=13mm (지면 위 13mm), 오차 발생해도 바닥 안 닿음
            'ROBOT_PICK_Z_OFFSET_MM':    '15',
            'ROBOT_APPROACH_OFFSET_MM':  '100',
            # 시뮬용 place drop zone — messy_place(425,50) 반대편에 안전 위치
            #  drop_pose: attach_link가 (300,-200,30)mm로 강하 → 그리퍼 open → 너트가
            #  17mm 자유낙하해 바닥에 안착. messy_place와 충분히 떨어져 충돌 없음.
            'ROBOT_ENABLE_PLACE':              '1',
            'ROBOT_PLACE_X_MM':                '300',
            'ROBOT_PLACE_Y_MM':                '-200',
            'ROBOT_PLACE_Z_MM':                '30',
            'ROBOT_PLACE_APPROACH_OFFSET_MM':  '100',
        },
        output='screen',
    )

    # 5. dynamic_pose 브리지 — gz의 model pose info를 ROS TFMessage로
    #    gz_gripper가 오브젝트 위치를 알기 위해 필요
    pose_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_pose_bridge',
        arguments=[
            f'/world/{WORLD_NAME}/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
        ],
        output='log',
    )

    # 6. attach/detach 토픽 ROS→GZ 브리지
    #    DetachableJoint plugin은 ignition transport 토픽만 인식하므로,
    #    gz_gripper가 발행하는 ROS std_msgs/Empty를 GZ ignition.msgs.Empty로 변환해 forward
    gripper_topic_bridge_args = []
    for i in range(NUM_BOLTS):
        gripper_topic_bridge_args.append(f'/gz/attach/bolt_{i}@std_msgs/msg/Empty]ignition.msgs.Empty')
        gripper_topic_bridge_args.append(f'/gz/detach/bolt_{i}@std_msgs/msg/Empty]ignition.msgs.Empty')
    for i in range(NUM_NUTS):
        gripper_topic_bridge_args.append(f'/gz/attach/nut_{i}@std_msgs/msg/Empty]ignition.msgs.Empty')
        gripper_topic_bridge_args.append(f'/gz/detach/nut_{i}@std_msgs/msg/Empty]ignition.msgs.Empty')

    gripper_topic_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_gripper_topic_bridge',
        arguments=gripper_topic_bridge_args,
        output='log',
    )

    # 7. gripper 브리지 — /gz/gripper/cmd → DetachableJoint attach/detach
    gz_gripper = Node(
        package='doobe_gazebo',
        executable='gz_gripper',
        name='gz_gripper',
        output='screen',
    )

    return LaunchDescription([
        dsr_gazebo,
        spawn_objects,
        gz_camera_relay,
        robot_action_node,
        pose_bridge,
        gripper_topic_bridge,
        gz_gripper,
    ])
