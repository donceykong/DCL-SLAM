"""Launch the full DCL-SLAM system with multiple robots and optional bag playback."""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Arguments
    lio_type_arg = DeclareLaunchArgument(
        'lio_type', default_value='1',
        description='1 for LIO-SAM, 2 for FAST-LIO')
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('dcl_slam'), 'config', 'dcl_lio_sam_params_ros2.yaml'
        ]),
        description='Path to ROS2 parameter YAML file')
    bag_path_arg = DeclareLaunchArgument(
        'bag_path',
        default_value=os.path.join(
            os.environ['HOME'], 'rosbag-data', 'S3E', 'S3E_Library_1'),
        description='Path to ROS2 bag directory')
    play_bag_arg = DeclareLaunchArgument(
        'play_bag', default_value='true',
        description='Whether to play the bag file')
    bag_rate_arg = DeclareLaunchArgument(
        'bag_rate', default_value='1.0',
        description='Bag playback rate')
    bag_delay_arg = DeclareLaunchArgument(
        'bag_delay', default_value='4.0',
        description='Seconds to wait before starting bag playback (lets nodes initialize)')
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Whether to launch rviz2')
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=PathJoinSubstitution([
            FindPackageShare('dcl_slam'), 'rviz', 'dcl_slam.rviz'
        ]),
        description='Path to rviz config file')

    lio_type = LaunchConfiguration('lio_type')
    params_file = LaunchConfiguration('params_file')
    bag_path = LaunchConfiguration('bag_path')
    play_bag = LaunchConfiguration('play_bag')
    bag_rate = LaunchConfiguration('bag_rate')
    bag_delay = LaunchConfiguration('bag_delay')
    rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    single_ugv_launch = PathJoinSubstitution([
        FindPackageShare('dcl_slam'), 'launch', 'single_ugv.launch.py'
    ])

    # RViz
    rviz_node = Node(
        condition=IfCondition(rviz),
        package='rviz2',
        executable='rviz2',
        name='dcl_rviz',
        arguments=['-d', rviz_config],
        output='screen',
    )

    # Loop visualization node
    loop_viz_node = Node(
        package='dcl_slam',
        executable='loop_visualization_node',
        name='loop_visualization_node',
        output='screen',
        parameters=[params_file],
    )

    # Robot instances
    # robot_prefix: internal DCL-SLAM namespace (a, b, c)
    # topic_ns: bag topic prefix (/Alpha, /Bob, /Carol for S3E dataset)
    robots = [
        {'prefix': 'a', 'topic_ns': '/Alpha'},
        {'prefix': 'b', 'topic_ns': '/Bob'},
        {'prefix': 'c', 'topic_ns': '/Carol'},
    ]

    robot_launches = []
    for robot in robots:
        robot_launches.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(single_ugv_launch),
                launch_arguments={
                    'robot_prefix': robot['prefix'],
                    'topic_ns': robot['topic_ns'],
                    'lio_type': lio_type,
                    'params_file': params_file,
                }.items(),
            )
        )

    # Bag playback (delayed to let nodes start up)
    bag_player = TimerAction(
        period=bag_delay,
        actions=[
            ExecuteProcess(
                condition=IfCondition(play_bag),
                cmd=[
                    'ros2', 'bag', 'play',
                    bag_path,
                    '--rate', bag_rate,
                    '--clock',
                ],
                output='screen',
            ),
        ],
    )

    return LaunchDescription([
        lio_type_arg,
        params_file_arg,
        bag_path_arg,
        play_bag_arg,
        bag_rate_arg,
        bag_delay_arg,
        rviz_arg,
        rviz_config_arg,
        rviz_node,
        loop_viz_node,
    ] + robot_launches + [
        bag_player,
    ])
