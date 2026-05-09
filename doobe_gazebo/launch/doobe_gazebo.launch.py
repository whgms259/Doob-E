# v1.13 | 2026.05.08 | robot_action+sort 통합본(robot_motion_node)으로 전환
# integration_node 머지로 robot_web/robot_action_node + robot_sort_node가 삭제되고
# 단일 robot_motion_node로 통합됨. 본 launch도 그에 맞춰 단일 ExecuteProcess로 단순화.

import os
import sys

# robot_motion_node가 import sim_dsr_shim, from sim_gripper import RG를
# 호출할 수 있도록 sim 헬퍼 디렉토리를 PYTHONPATH로 주입.
# 실제 파일은 doobe_gazebo/doobe_gazebo/ 안에 있음.
SIM_HELPER_DIR = os.path.expanduser('~/doobE/src/doobe_gazebo/doobe_gazebo')
SIM_PYTHONPATH = SIM_HELPER_DIR + (':' + os.environ['PYTHONPATH'] if os.environ.get('PYTHONPATH') else '')

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


WORLD_NAME = 'doobe'
# spawn_objects.launch.py에 전달하는 초기 값
NUM_BOLTS = 0
NUM_NUTS  = 3
# Over-bridge — 가제보 켜둔 채 spawn_objects를 추가로 호출(name_seed 사용)해
# 새 nut/bolt 객체가 생겨도 attach/detach 토픽이 미리 브리지되어 있어 grasp 가능.
# 0~MAX_BRIDGED_OBJECTS-1 범위. 메모리 비용 작아 넉넉히 잡음.
MAX_BRIDGED_OBJECTS = 10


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

    # 4. robot_motion_node (Phase 3: SIM_MODE=gazebo로 실물과 동일 코드 실행)
    #    pick (단발) + sort (배치) 모두 단일 노드 — _execute_pick 공통 primitive +
    #    sort _deliver_to. /robot/target_candidate + /robot/sort_task 둘 다 수신.
    robot_motion_node = ExecuteProcess(
        cmd=[
            sys.executable,
            os.path.expanduser('~/doobE/src/robot_motion_node/robot_motion_node/robot_motion_node.py'),
        ],
        additional_env={
            'PYTHONPATH':            SIM_PYTHONPATH,  # sim_dsr_shim / sim_gripper 임포트
            'ROBOT_SIM_MODE':        'gazebo',
            'ROBOT_MOTION_DRY_RUN':  '0',  # 실제 모션 실행
            'ROBOT_ENABLE_PICK':     '1',  # 단발 pick 활성화
            'ROBOT_EXECUTE_SORT':    '1',  # 배치 sort 활성화
            # Firebase 인증키 — process2 (home POSX/POSJ + transit Z) + bin_positions
            'ROBOT_FIREBASE_KEY':    os.path.expanduser('~/doobE/serviceAccountKey.json'),
            # 시뮬용 pick (단발) offset — attach_link는 fingertip보다 15mm 위.
            # ROBOT_PICK_Z_OFFSET_MM=25 → descend 후 fingertip이 ground 위 안전 마진 확보.
            'ROBOT_PICK_Z_OFFSET_MM':        '25',
            'ROBOT_APPROACH_OFFSET_MM':      '100',
            # SIM 모션 속도 — sim_dsr_shim이 vel(mm/s)로 duration 계산.
            # 이전 20/10은 너무 느려서 시연 답답함. motion_node default(90/40)에 근접한
            # 80/40으로 올려 transit 213mm을 ~2.7s에 처리. 너무 빨라 jerky하면 낮추세요.
            'ROBOT_SORT_VEL':                '80.0',
            'ROBOT_SORT_ACC':                '80.0',
            'ROBOT_SORT_PICK_VEL':           '40.0',
            'ROBOT_SORT_PICK_ACC':           '40.0',
            # SIM-safe sort pick: pick_pose.z = obj.z + 30. depth 검출이 nut top 정확히
            # 잡히기 시작한 후, 끝단이 바닥에 살짝 닿는 거 방지하려고 30으로 올림.
            # 계산: pick_pose.z = obj.z + 30 → descend -15 → attach_link = obj.z + 15
            # → fingertip = attach_link - 15 = obj.z (너트 top 높이 = 테이블 위 ~10mm).
            'ROBOT_SORT_PICK_Z_OFFSET_MM':   '30.0',
            # 강하 거리 — SIM calibrate -15mm (baseline -20보다 5mm 짧음). 글로벌 fallback.
            # robot_motion_node DEFAULT_DESCEND_OVERRIDES (red_bolt -20, bolt -30, nut -17, tool -15)는
            # real-robot 캘리브라 SIM에 맞지 않음 → 아래 selector별 env로 -15 통일 override.
            'ROBOT_SORT_PICK_DESCEND_MM':                 '-15.0',
            'ROBOT_SORT_PICK_DESCEND_MM_red_bolt':        '-15.0',
            'ROBOT_SORT_PICK_DESCEND_MM_bolt':            '-15.0',
            'ROBOT_SORT_PICK_DESCEND_MM_nut':             '-15.0',
            'ROBOT_SORT_PICK_DESCEND_MM_tool':            '-15.0',
            # SIM 기준 home pose — sim_dsr_shim에서 검증된 attach_link HOME 좌표.
            # robot_motion_node default는 real-robot용이라 SIM에선 충돌. ORIGIN_POS 값이
            # _resolve_sort_plan의 pick_rz와 refresh_remaining_plan의 home 복귀 둘 다 사용.
            'ROBOT_SORT_ORIGIN_POS':         '367.93,6.11,234.42,-117.40,179.97,-27.39',
            # SIM transit Z — ORIGIN_POS.z(234.42)와 동일하게 설정. real-robot default 425는
            # SIM에서 IK 풀이 실패하는 영역. 234로 가면 home과 같은 z이라 reachability 보장.
            'ROBOT_MOTION_TRANSIT_Z_MM':     '234.42',
            # SIM drop z offset — Firebase bin_positions의 real-flange z를 SIM attach_link로
            # 변환 (-185mm). 이전 robot_sort_node에서 검증된 값. real-robot은 default 0.
            'ROBOT_SORT_SIM_DROP_Z_OFFSET_MM': '-185.0',
            # 마지막 item 정리 후 ORIGIN_POS(home)로 복귀 — 시퀀스 자연스럽게 완료.
            # load_home_posx의 SIM bypass가 ORIGIN_POS env를 home_posx로 사용해
            # Firebase 없이도 동작 (이전엔 Firebase 의존이라 비활성이었음).
            'ROBOT_MOTION_RETURN_HOME':      '1',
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
    # Over-bridge: nut/bolt 0~MAX_BRIDGED_OBJECTS-1 모두 사전 등록.
    # 가제보 켜둔 채 spawn_objects(name_seed=N)으로 추가된 객체도 자동으로 attach/detach 가능.
    gripper_topic_bridge_args = []
    for i in range(MAX_BRIDGED_OBJECTS):
        gripper_topic_bridge_args.append(f'/gz/attach/bolt_{i}@std_msgs/msg/Empty]ignition.msgs.Empty')
        gripper_topic_bridge_args.append(f'/gz/detach/bolt_{i}@std_msgs/msg/Empty]ignition.msgs.Empty')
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
        robot_motion_node,
        pose_bridge,
        gripper_topic_bridge,
        gz_gripper,
    ])
