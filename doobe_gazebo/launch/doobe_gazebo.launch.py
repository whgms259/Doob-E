# v1.2 | 2026.05.04 | gripper:=rg2 추가 (누락 수정)

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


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
                    'num_bolts': '3',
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

    # 4. Gazebo용 task executor
    #    (/system/command 수신 → gz_motion으로 pick/place → /robot/status 발행)
    gz_task_executor = Node(
        package='doobe_gazebo',
        executable='gz_task_executor',
        name='gz_task_executor',
        output='screen',
    )

    return LaunchDescription([
        dsr_gazebo,
        spawn_objects,
        gz_camera_relay,
        gz_task_executor,
    ])
