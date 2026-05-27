"""Baseline OpenRatSLAM launch (main_lv + main_pc + main_em + main_vo).

Starts the four original RatSLAM nodes with a dataset-specific YAML.
This is the apples-to-apples baseline for the PaddleOCR experiment.

Portability:
    - Config path defaults to "<this_file>/../config/config_<dataset>.yaml".
      Because os.path.dirname(os.path.realpath(__file__)) resolves whether the
      file is loaded from the source tree or from the installed share dir,
      the default works under both invocation styles:
          ros2 launch paddleocr_ros kaist.launch.py         (installed)
          ros2 launch <repo>/launch/kaist.launch.py         (direct path)
    - ratslam's media_path is resolved via ament_index, which only requires
      the ratslam package to be on AMENT_PREFIX_PATH (rolling_ws_1 source).
    - No '$(find-pkg-share paddleocr_ros)' — paddleocr_ros does NOT need to
      be sourced for this file to launch.

Arguments:
    dataset:  picks config_<dataset>.yaml from the bundled config dir.
              default = kaist
    config:   absolute path to a YAML. Overrides dataset-based default.
              default = ''  (use dataset-based default)

Usage:
    ros2 launch paddleocr_ros kaist.launch.py
    ros2 launch paddleocr_ros kaist.launch.py dataset:=school
    ros2 launch paddleocr_ros kaist.launch.py config:=/abs/path/my_config.yaml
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
            package="ratslam", executable="ratslam_lv",
            name="ratslam_view_template",
            parameters=common, output="screen",
        ),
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
            "dataset", default_value="kaist",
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
