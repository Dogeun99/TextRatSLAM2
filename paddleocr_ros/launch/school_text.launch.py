"""Text-based SLAM launch for bags without /odom (need VO).

Launches ratslam_pc + ratslam_em + ratslam_vo:
    - ratslam_lv is replaced by paddleocr_ros's bridge_node.
    - ratslam_vo is INCLUDED because the target bag (school dataset) only
      provides camera frames; odometry has to be computed from images.

Default dataset is 'school'. Swap with `dataset:=...` for any bag that
likewise lacks /odom.

Portability: see kaist.launch.py docstring — identical rules apply here.

Companion launch (must be started in a second shell):
    ros2 launch paddleocr_ros ocr.launch.py

Usage:
    ros2 launch paddleocr_ros school_text.launch.py
    ros2 launch paddleocr_ros school_text.launch.py dataset:=stlucia
    ros2 launch paddleocr_ros school_text.launch.py config:=/abs/path/my.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


_LAUNCH_DIR = os.path.dirname(os.path.realpath(__file__))
_CONFIG_DIR = os.path.abspath(os.path.join(_LAUNCH_DIR, os.pardir, "config"))


def _resolve_config(context) -> str:
    explicit = LaunchConfiguration("config").perform(context).strip()
    if explicit:
        return explicit
    dataset = LaunchConfiguration("dataset").perform(context).strip()
    return os.path.join(_CONFIG_DIR, f"config_{dataset}.yaml")


def launch_setup(context, *args, **kwargs):
    config_path = _resolve_config(context)
    media_path = os.path.join(
        get_package_share_directory("ratslam"), "media"
    )

    common = [
        config_path,
        {"use_sim_time": True, "topic_root": ""},
    ]
    pc_em = common + [{
        "media_path": media_path,
        "image_file": "irat_sm.tga",
    }]

    return [
        Node(
            package="ratslam", executable="ratslam_pc",
            name="ratslam_pose_cells",
            parameters=pc_em, output="screen",
        ),
        Node(
            package="ratslam", executable="ratslam_em",
            name="ratslam_experience_map",
            parameters=pc_em, output="screen",
        ),
        Node(
            package="ratslam", executable="ratslam_vo",
            name="ratslam_visual_odometry",
            parameters=common, output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "dataset", default_value="school",
            description=(
                "Dataset name. Loads config_<dataset>.yaml from the bundled "
                "config dir."
            ),
        ),
        DeclareLaunchArgument(
            "config", default_value="",
            description=(
                "Explicit config YAML path. If set, overrides the dataset "
                "argument."
            ),
        ),
        OpaqueFunction(function=launch_setup),
    ])
