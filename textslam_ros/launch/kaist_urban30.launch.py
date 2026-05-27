# kaist_urban30.launch.py
# Launch textslam_node with KAIST Urban30 configuration.
# Phase 3-B-1: launch skeleton. textslam_node 본문은 Phase 3-B-3에서 구현.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution([
        FindPackageShare('textslam_ros'),
        'config',
        'kaist_urban30.yaml',
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config,
            description='Dataset-specific ROS2 parameter file',
        ),
        Node(
            package='textslam_ros',
            executable='textslam_node',
            name='textslam_node',
            output='screen',
            parameters=[LaunchConfiguration('config_file')],
        ),
    ])
