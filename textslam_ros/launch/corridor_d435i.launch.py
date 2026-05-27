# corridor_d435i.launch.py
# Launch textslam_node with D435i corridor (gnu_data3) configuration.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution([
        FindPackageShare('textslam_ros'),
        'config',
        'corridor_d435i.yaml',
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
