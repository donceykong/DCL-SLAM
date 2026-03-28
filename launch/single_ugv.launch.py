"""Launch a single UGV robot with either LIO-SAM or FAST-LIO."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Arguments
    robot_prefix_arg = DeclareLaunchArgument(
        'robot_prefix', default_value='a',
        description='Robot namespace prefix for DCL-SLAM internal comms (a, b, c, ...)')
    topic_ns_arg = DeclareLaunchArgument(
        'topic_ns', default_value='',
        description='Sensor topic namespace from bag (e.g., /Alpha, /Bob, /Carol). '
                    'If empty, uses the robot_prefix namespace.')
    lio_type_arg = DeclareLaunchArgument(
        'lio_type', default_value='1', description='1 for LIO-SAM, 2 for FAST-LIO')
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('dcl_slam'), 'config', 'dcl_lio_sam_params_ros2.yaml'
        ]),
        description='Path to ROS2 parameter YAML file')

    robot_prefix = LaunchConfiguration('robot_prefix')
    topic_ns = LaunchConfiguration('topic_ns')
    lio_type = LaunchConfiguration('lio_type')
    params_file = LaunchConfiguration('params_file')

    is_lio_sam = PythonExpression(["'", lio_type, "' == '1'"])
    is_fast_lio = PythonExpression(["'", lio_type, "' == '2'"])

    # Extra parameter to override sensor topic namespace
    topic_ns_param = {'topic_ns': topic_ns}

    # LIO-SAM nodes (lio_type == 1)
    lio_sam_group = GroupAction(
        condition=IfCondition(is_lio_sam),
        actions=[
            PushRosNamespace(robot_prefix),
            Node(
                package='dcl_lio_sam',
                executable='dcl_lio_sam_imuPreintegration',
                name='dcl_lio_sam_imuPreintegration',
                output='screen',
                parameters=[params_file, topic_ns_param],
            ),
            Node(
                package='dcl_lio_sam',
                executable='dcl_lio_sam_imageProjection',
                name='dcl_lio_sam_imageProjection',
                output='screen',
                parameters=[params_file, topic_ns_param],
            ),
            Node(
                package='dcl_lio_sam',
                executable='dcl_lio_sam_featureExtraction',
                name='dcl_lio_sam_featureExtraction',
                output='screen',
                parameters=[params_file, topic_ns_param],
            ),
            Node(
                package='dcl_lio_sam',
                executable='dcl_lio_sam_mapOptmization',
                name='dcl_lio_sam_mapOptmization',
                output='screen',
                parameters=[params_file, topic_ns_param],
            ),
        ],
    )

    # FAST-LIO node (lio_type == 2)
    fast_lio_group = GroupAction(
        condition=IfCondition(is_fast_lio),
        actions=[
            PushRosNamespace(robot_prefix),
            Node(
                package='dcl_fast_lio',
                executable='fastlio_mapping',
                name='laserMapping',
                output='screen',
                parameters=[params_file, topic_ns_param],
            ),
        ],
    )

    return LaunchDescription([
        robot_prefix_arg,
        topic_ns_arg,
        lio_type_arg,
        params_file_arg,
        lio_sam_group,
        fast_lio_group,
    ])
