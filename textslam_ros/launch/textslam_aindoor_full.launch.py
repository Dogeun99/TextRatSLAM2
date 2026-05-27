# textslam_aindoor_full.launch.py
# TextSLAM AIndoorLoop end-to-end (textslam_node + ratslam_pc + ratslam_em).
# Phase 3-D-2-indoor-A: seq 인자로 8 시퀀스 (Seq_01~Seq_08) 중 선택.
# PaddleOCR detection 은 bag 에 사전 포함.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share_str = get_package_share_directory('textslam_ros')
    pkg_share = FindPackageShare('textslam_ros')

    seq_arg = DeclareLaunchArgument(
        'seq',
        default_value='Seq_01',
        description='AIndoorLoop sequence (Seq_01 ~ Seq_08)'
    )
    seq = LaunchConfiguration('seq')

    # 시퀀스별 ROS2 yaml (Phase 3-D-2-indoor-A 작업 6 에서 8개 작성)
    textslam_config = PathJoinSubstitution([
        pkg_share, 'config',
        ['textslam_aindoor_', seq, '.yaml']
    ])

    ratslam_config = os.path.join(
        pkg_share_str, 'config', 'ratslam', 'aindoor_ratslam.yaml')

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
        seq_arg,
        Node(
            package='textslam_ros',
            executable='textslam_node',
            name='textslam_node',
            output='screen',
            parameters=[textslam_config],
        ),
        Node(
            package='ratslam',
            executable='ratslam_pc',
            name='ratslam_pose_cells',
            parameters=ratslam_pc_em_params,
            output='screen',
        ),
        Node(
            package='ratslam',
            executable='ratslam_em',
            name='ratslam_experience_map',
            parameters=ratslam_pc_em_params,
            output='screen',
        ),
        Node(
            package='textslam_ros',
            executable='frame_id_republisher_node.py',
            name='frame_id_republisher',
            output='screen',
            parameters=[{'target_frame': 'odom'}],
        ),
    ])
