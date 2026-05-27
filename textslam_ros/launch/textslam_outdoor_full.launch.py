# textslam_outdoor_full.launch.py
# TextSLAM Outdoor Seq_07 end-to-end:
#   textslam_node + ratslam_pc + ratslam_em
# PaddleOCR detection 은 bag 에 사전 포함 (ocr_node launch 안 함).

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('textslam_ros')

    textslam_config = os.path.join(
        pkg_share, 'config', 'textslam_outdoor_Seq_07.yaml')
    ratslam_config = os.path.join(
        pkg_share, 'config', 'ratslam', 'corridor_d435i_ratslam.yaml')

    ratslam_share = get_package_share_directory('ratslam')
    media_path = os.path.join(ratslam_share, 'media')

    ratslam_pc_em_params = [
        ratslam_config,
        {
            'use_sim_time': False,
            'topic_root': '',
            'media_path': media_path,
            'image_file': 'irat_sm.tga',
        },
    ]

    return LaunchDescription([
        # TextSLAM frontend bridge
        Node(
            package='textslam_ros',
            executable='textslam_node',
            name='textslam_node',
            output='screen',
            parameters=[textslam_config],
        ),

        # OpenRatSLAM2 Pose Cell network
        Node(
            package='ratslam',
            executable='ratslam_pc',
            name='ratslam_pose_cells',
            parameters=ratslam_pc_em_params,
            output='screen',
        ),

        # OpenRatSLAM2 Experience Map
        Node(
            package='ratslam',
            executable='ratslam_em',
            name='ratslam_experience_map',
            parameters=ratslam_pc_em_params,
            output='screen',
        ),
    ])
