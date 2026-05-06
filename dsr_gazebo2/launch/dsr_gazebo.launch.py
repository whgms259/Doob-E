# v1.7 | 2026.05.06 | joint_state_broadcaster 누락 수정 (TF 트리 끊김 해결)
#  dsr_bringup2
#  Author: Minsoo Song (minsoo.song@doosan.com)
#
#  Copyright (c) 2024 Doosan Robotics
#  Use of this source code is governed by the BSD, see LICENSE
#

import os

from launch import LaunchDescription
from launch.actions import RegisterEventHandler,DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, GroupAction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, LaunchConfigurationEquals, UnlessCondition

from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution, LaunchConfiguration, PythonExpression

from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from dsr_bringup2.utils import read_update_rate


ARGUMENTS =[
    DeclareLaunchArgument('name',  default_value = '',     description = 'NAME_SPACE'     ),
    DeclareLaunchArgument('model', default_value = 'm1013',     description = 'ROBOT_MODEL'    ),
    DeclareLaunchArgument('color', default_value = 'white',     description = 'ROBOT_COLOR'    ),
    DeclareLaunchArgument('gui',   default_value = 'false',     description = 'Start RViz2'    ),
    DeclareLaunchArgument('use_gazebo',   default_value = 'true',     description = 'Start Gazebo'    ),

    DeclareLaunchArgument('x',   default_value = '0',     description = 'Location x on Gazebo '    ),
    DeclareLaunchArgument('y',   default_value = '0',     description = 'Location y on Gazebo'    ),
    DeclareLaunchArgument('z',   default_value = '0',     description = 'Location z on Gazebo'    ),
    DeclareLaunchArgument('R',   default_value = '0',     description = 'Location Roll on Gazebo'    ),
    DeclareLaunchArgument('P',   default_value = '0',     description = 'Location Pitch on Gazebo'    ),
    DeclareLaunchArgument('Y',   default_value = '0',     description = 'Location Yaw on Gazebo'    ),
    DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation time'),
    DeclareLaunchArgument('remap_tf',   default_value = 'false',     description = 'REMAP TF'    ),
    DeclareLaunchArgument('gripper',    default_value = 'none',      description = 'GRIPPER MODEL'),
]

def generate_launch_description():
    # Initialize Arguments
    gui = LaunchConfiguration("gui")
    update_rate = str(read_update_rate())

    # Make dsr_gazebo2 model directory visible to Ignition Gazebo
    gazebo2_model_dir = os.path.join(get_package_share_directory('dsr_gazebo2'), 'model')
    set_ign_resource_path = SetEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH',
        value=gazebo2_model_dir
    )

    # gazebo (doobe.sdf includes sensors-system plugin required for camera)
    world_file = os.path.join(get_package_share_directory('dsr_gazebo2'), 'worlds', 'doobe.sdf')
    gui_config = os.path.join(get_package_share_directory('dsr_gazebo2'), 'worlds', 'doobe_gui.config')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]
        ),
        launch_arguments={"gz_args": f" -r -v 3 --gui-config {gui_config} {world_file}"}.items(),
    )

    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        namespace=PathJoinSubstitution([LaunchConfiguration('name'), "gz"]),
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            LaunchConfiguration('model'),
            "-allow_renaming",
            "true",
            "-x",
            LaunchConfiguration('x'),
            "-y",
            LaunchConfiguration('y'),
            "-z",
            LaunchConfiguration('z'),
            "-R",
            LaunchConfiguration('R'),
            "-P",
            LaunchConfiguration('P'),
            "-Y",
            LaunchConfiguration('Y'),
        ],
    )

    # Get URDF via xacro
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("dsr_description2"),
                    "xacro",
                    LaunchConfiguration('model'),
                ]
            ),
            ".urdf.xacro",
            " ",
            "use_gazebo:=",
            LaunchConfiguration('use_gazebo'),
            " ",
            "color:=",
            LaunchConfiguration('color'),
            " ",
            "namespace:=",
            PathJoinSubstitution([LaunchConfiguration('name'), "gz"]),
            " update_rate:=", update_rate,
            " gripper:=", LaunchConfiguration('gripper'),
        ]
    )

    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("dsr_description2"), "rviz", "default.rviz"]
    )

    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=PathJoinSubstitution([LaunchConfiguration('name'), "gz"]),
        output="screen",
        parameters=[robot_description],
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        condition=IfCondition(gui),
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        namespace=PathJoinSubstitution([LaunchConfiguration('name'), "gz"]),
        arguments=["joint_state_broadcaster", "--controller-manager", "controller_manager"],
    )
        # condition=LaunchConfigurationEquals('use_sim_time', 'false')
    # Delay rviz start after `joint_state_broadcaster`
    delay_rviz_after_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rviz_node],
        )
    )

    original_tf_nodes = GroupAction(
        actions=[
            node_robot_state_publisher,
        ],
        condition=UnlessCondition(LaunchConfiguration('remap_tf'))
    )

    remapped_tf_nodes = GroupAction(
        actions=[
            SetRemap(src='/tf', dst='tf'),
            SetRemap(src='/tf_static', dst='tf_static'),
            node_robot_state_publisher,
        ],
        condition=IfCondition(LaunchConfiguration('remap_tf'))
    )

    dsr_position_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        namespace=PathJoinSubstitution([LaunchConfiguration('name'), "gz"]),
        arguments=["dsr_position_controller", "--controller-manager", "controller_manager"],
    )


    # launch issue position controller
    dsr_position_controller_spawner_action = TimerAction(
        period=2.0,
        actions=[dsr_position_controller_spawner]
    )

    # joint_state_broadcaster: gz_ros2_control이 시뮬레이션 joint 상태를
    # /gz/joint_states로 발행 → robot_state_publisher가 TF 계산
    joint_state_broadcaster_spawner_action = TimerAction(
        period=2.0,
        actions=[joint_state_broadcaster_spawner]
    )

    # launch issue position controller
    # joint_state_broadcaster_spawner_action = TimerAction(
    #     period=2.0,
    #     actions=[joint_state_broadcaster_spawner]
    # )

    # Delay start of robot_controller after `joint_state_broadcaster`
    # delay_dsr_position_controller_spawner_after_joint_state_broadcaster_spawner = RegisterEventHandler(
    #     event_handler=OnProcessExit(
    #         target_action=joint_state_broadcaster_spawner,
    #         on_exit=[dsr_position_controller_spawner_action],
    #     )
    # )

    # ros_gz_bridge: bridge Ignition camera topic → ROS2
    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='camera_bridge',
        arguments=[
            '/d435i/color/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/d435i/color/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            '/d435i/depth/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
        ],
        output='log',
    )

    nodes = [
        set_ign_resource_path,
        gazebo,
        original_tf_nodes,
        remapped_tf_nodes,
        gz_spawn_entity,
        dsr_position_controller_spawner_action,
        joint_state_broadcaster_spawner_action,
        camera_bridge,
        # delay_dsr_position_controller_spawner_after_joint_state_broadcaster_spawner
    ]

    return LaunchDescription(ARGUMENTS + nodes)
