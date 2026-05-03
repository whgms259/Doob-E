# Copied from dsr_gazebo2/launch/dsr_gazebo.launch.py
# Only change: gz_args adds "-s" (server-only, no GUI) to avoid OGRE2/EGL hang on NVIDIA.
# cobot_ws original is NOT modified.

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription,
    TimerAction, GroupAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (
    Command, FindExecutable, PathJoinSubstitution, LaunchConfiguration,
)
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare


ARGUMENTS = [
    DeclareLaunchArgument('name',         default_value='',      description='NAME_SPACE'),
    DeclareLaunchArgument('model',        default_value='m1013', description='ROBOT_MODEL'),
    DeclareLaunchArgument('color',        default_value='white', description='ROBOT_COLOR'),
    DeclareLaunchArgument('gui',          default_value='false', description='Start RViz2'),
    DeclareLaunchArgument('use_gazebo',   default_value='true',  description='Start Gazebo'),
    DeclareLaunchArgument('x',            default_value='0',     description='Location x'),
    DeclareLaunchArgument('y',            default_value='0',     description='Location y'),
    DeclareLaunchArgument('z',            default_value='0',     description='Location z'),
    DeclareLaunchArgument('R',            default_value='0',     description='Location Roll'),
    DeclareLaunchArgument('P',            default_value='0',     description='Location Pitch'),
    DeclareLaunchArgument('Y',            default_value='0',     description='Location Yaw'),
    DeclareLaunchArgument('use_sim_time', default_value='true',  description='Use simulation time'),
    DeclareLaunchArgument('remap_tf',     default_value='false', description='REMAP TF'),
]


def generate_launch_description():
    # -s = server-only mode, no Gazebo GUI (prevents OGRE2/EGL hang on NVIDIA)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]
        ),
        launch_arguments={
            "gz_args": " -s -r -v 3 empty.sdf",
            "on_exit_shutdown": "",  # empty string = falsy → prevents Shutdown() on Gazebo exit
        }.items(),
    )

    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        namespace=PathJoinSubstitution([LaunchConfiguration('name'), "gz"]),
        arguments=[
            "-topic", "robot_description",
            "-name",  LaunchConfiguration('model'),
            "-allow_renaming", "true",
            "-x", LaunchConfiguration('x'),
            "-y", LaunchConfiguration('y'),
            "-z", LaunchConfiguration('z'),
            "-R", LaunchConfiguration('R'),
            "-P", LaunchConfiguration('P'),
            "-Y", LaunchConfiguration('Y'),
        ],
    )

    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name="xacro")]),
        " ",
        PathJoinSubstitution([FindPackageShare("dsr_description2"), "xacro", LaunchConfiguration('model')]),
        ".urdf.xacro",
        " use_gazebo:=", LaunchConfiguration('use_gazebo'),
        " color:=",      LaunchConfiguration('color'),
        " namespace:=",  PathJoinSubstitution([LaunchConfiguration('name'), "gz"]),
    ])

    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=PathJoinSubstitution([LaunchConfiguration('name'), "gz"]),
        output="screen",
        parameters=[{"robot_description": robot_description_content}],
    )

    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("dsr_description2"), "rviz", "default.rviz"]
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    original_tf_nodes = GroupAction(
        actions=[node_robot_state_publisher],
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

    dsr_position_controller_spawner_action = TimerAction(
        period=2.0,
        actions=[dsr_position_controller_spawner]
    )

    return LaunchDescription(ARGUMENTS + [
        gazebo,
        original_tf_nodes,
        remapped_tf_nodes,
        gz_spawn_entity,
        dsr_position_controller_spawner_action,
    ])
