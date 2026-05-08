# v1.12 | 2026.05.07 | sim_dsr_shim/sim_gripper/pick_nearest_nut을 doobe_gazebo로 이전 + PYTHONPATH 주입

import os
import sys

# robot_action_node / robot_sort_node가 import sim_dsr_shim, from sim_gripper import RG를
# 호출할 수 있도록 sim 헬퍼 디렉토리를 PYTHONPATH로 주입.
# 실제 파일은 doobe_gazebo/doobe_gazebo/ 안에 있고, robot_*_node는 sungyu의 robot_web 영역에 그대로 둠.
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
                    'num_bolts': '2',
                    'num_nuts':  '2',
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

    # 4a. robot_action_node (Phase 3: SIM_MODE=gazebo로 실물과 동일 코드 실행)
    #    /robot/target_candidate 수신 → sim_dsr_shim.movel(IK) → sim_gripper → /robot/status
    robot_action_node = ExecuteProcess(
        cmd=[
            sys.executable,
            os.path.expanduser('~/doobE/src/robot_web/robot_action_node.py'),
        ],
        additional_env={
            'PYTHONPATH':                SIM_PYTHONPATH,  # sim_dsr_shim / sim_gripper 임포트
            'ROBOT_SIM_MODE':            'gazebo',
            'ROBOT_ACTION_DRY_RUN':      '0',  # 실제 모션 실행
            'ROBOT_ENABLE_PICK':         '1',  # 풀 pick 사이클
            # 시뮬용 pick offset:
            #  - attach_link는 fingertip보다 15mm 위
            #  - approach: attach_link = obj_top + PICK_Z_OFFSET_MM
            #  - descend(-15) 후: attach_link = obj_top + PICK_Z_OFFSET_MM - 15
            #  - 이전 15는 descend 후 fingertip이 ground 2mm 아래로 박혀 그리퍼-지면
            #    충돌 → 객체 위치 미세 시프트 발생 (사용자 보고: 2번째 너트 좌표 빗나감).
            #  - 25로 올림: descend 후 attach_link 23mm → fingertip 8mm (너트 중간).
            #    ground 클리어 + 그립 품질 모두 확보.
            'ROBOT_PICK_Z_OFFSET_MM':    '25',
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

    # 4b. robot_sort_node — /robot/sort_task 수신해 배치 pick+place
    #    Firebase에서 destinations(bin_positions) 로드. 단일 너트 명령은
    #    여전히 robot_action_node가 처리, 정리/sort 명령만 이쪽으로 옴.
    robot_sort_node = ExecuteProcess(
        cmd=[
            sys.executable,
            os.path.expanduser('~/doobE/src/robot_web/robot_sort_node.py'),
        ],
        additional_env={
            'PYTHONPATH':           SIM_PYTHONPATH,  # sim_dsr_shim / sim_gripper 임포트
            'ROBOT_SIM_MODE':       'gazebo',
            'ROBOT_SORT_DRY_RUN':   '0',  # 실제 모션 실행
            'ROBOT_EXECUTE_SORT':   '1',  # 풀 sort 사이클 활성화
            # Firebase 인증키 — workspace 루트(/home/yun/doobE/), git에 안 잡히는 위치
            'ROBOT_FIREBASE_KEY':   os.path.expanduser('~/doobE/serviceAccountKey.json'),
            # sim용 모션 속도 (실물보다 보수적)
            'ROBOT_SORT_VEL':       '20.0',
            'ROBOT_SORT_ACC':       '20.0',
            'ROBOT_SORT_PICK_VEL':  '10.0',
            'ROBOT_SORT_PICK_ACC':  '10.0',
            # 충돌 회피 — pick 직전 상공 진입 + place 후 상공 복귀 (lift-before-lateral)
            'ROBOT_SORT_APPROACH_OFFSET_MM': '100.0',
            # pick_pose에 base z를 이 값만큼 올림 — 그리퍼 지면 충돌 방지 (sim attach_link 기준).
            # action_node와 동일 컨벤션. 이전 15는 descend(-15) 후 fingertip이 ground 2mm 밑으로
            # 박혀 객체 위치 시프트 → 다음 item 좌표 빗나감 회귀. 25로 올려 fingertip 8mm 위에서 그립.
            'ROBOT_SORT_PICK_Z_OFFSET_MM':   '25.0',
            # 강하 거리 — yun이 SIM에서 calibrate한 -15mm (baseline default -20보다 5mm 짧음).
            # pick_pose에서 이 값만큼 상대 강하 후 그리퍼 닫음.
            'ROBOT_SORT_PICK_DESCEND_MM':    '-15.0',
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
        robot_action_node,
        robot_sort_node,
        pose_bridge,
        gripper_topic_bridge,
        gz_gripper,
    ])
