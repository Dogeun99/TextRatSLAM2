# corridor_d435i_full.launch.py
# End-to-end pipeline for D435i Corridor (or other datasets via launch args):
#   ocr_node (paddleocr_ros) → textslam_node (this package) → ratslam_pc + ratslam_em
#
# RatSLAM main_lv 와 main_vo 는 launch 안 함:
#   - main_lv (SAD view template) → textslam_node 가 /view_template 발행으로 대체
#   - main_vo (VO) → textslam_node 가 /odom 발행으로 대체
# 본 통합의 contribution: TextSLAM frontend → OpenRatSLAM2 backend 의 full-pathway bridge.
#
# Phase 3-C-pre: image_topic / use_compressed launch arg 추가로 다중 데이터셋 빠른 점검 가능.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('textslam_ros')

    textslam_config = os.path.join(pkg_share, 'config', 'corridor_d435i.yaml')
    ratslam_config = os.path.join(
        pkg_share, 'config', 'ratslam', 'corridor_d435i_ratslam.yaml')

    ratslam_share = get_package_share_directory('ratslam')
    media_path = os.path.join(ratslam_share, 'media')

    # Launch arguments — override per dataset
    image_topic_arg = DeclareLaunchArgument(
        'image_topic',
        default_value='/camera/camera/color/image_raw',
        description='Image topic (D435i: /camera/camera/color/image_raw, '
                    'KAIST/GNU: /camera/image/compressed)',
    )
    use_compressed_arg = DeclareLaunchArgument(
        'use_compressed',
        default_value='false',
        description='true if image topic is sensor_msgs/CompressedImage',
    )

    image_topic = LaunchConfiguration('image_topic')
    use_compressed_str = LaunchConfiguration('use_compressed')
    # bool conversion for ROS2 parameter (PythonExpression evaluates at launch)
    use_compressed_bool = PythonExpression([
        '"', use_compressed_str, '".lower() in ("true", "1", "yes")'
    ])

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
        image_topic_arg,
        use_compressed_arg,
        LogInfo(msg=['Pipeline starting with image_topic=', image_topic,
                     ' use_compressed=', use_compressed_str]),

        # PaddleOCR detection node
        Node(
            package='paddleocr_ros',
            executable='ocr_node',
            name='ocr_node',
            output='screen',
            parameters=[{
                'image_topic': image_topic,
                'use_compressed': use_compressed_bool,
            }],
        ),

        # TextSLAM frontend bridge
        Node(
            package='textslam_ros',
            executable='textslam_node',
            name='textslam_node',
            output='screen',
            parameters=[
                textslam_config,
                {
                    'image_topic': image_topic,
                    'use_compressed_image': use_compressed_bool,
                },
            ],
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
