# textslam.launch.py
# TextSLAM frontend node launch.
# Phase 3-A: placeholder. Parameters and arguments to be filled in Phase 3-B.

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='textslam_ros',
            executable='textslam_node',
            name='textslam_node',
            output='screen',
            parameters=[{
                # 'textslam_yaml_path': '/home/asmr/textslam_data/test_run.yaml',
                # 'image_topic': '/camera/image_raw',
                # 'detections_topic': '/paddleocr/detections',
                # 'view_template_topic': '/view_template',
            }],
        ),
    ])
