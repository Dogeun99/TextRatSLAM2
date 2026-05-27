"""Text-based SLAM launch for indoor corridor bags with pre-computed VIO.

Launches ratslam_pc + ratslam_em only:
    - ratslam_lv (SAD view template) is replaced by paddleocr_ros's bridge_node
      which publishes /view_template directly.
    - ratslam_vo is NOT launched because the target bag (school corridor
      with RTAB-Map) already streams /vio/odom; bridge_node (with
      disable_odom:=false) converts it to /odom for main_pc.

Default dataset is 'corridor'. Swap to any other dataset with a matching
config_<name>.yaml in the bundled config dir.

Portability: config path is resolved relative to this launch file via
os.path.dirname(__file__). No absolute paths, no dependency on paddleocr_ros
being sourced — the launch file works with only rolling_ws_1 on
AMENT_PREFIX_PATH (ratslam media_path is resolved via ament_index).

Companion launches (must be started in other shells):
    # OCR + bridge (VIO odom 사용, sensor_msgs/Image 구독)
    ros2 launch paddleocr_ros ocr.launch.py \\
        image_topic:=/camera/camera/color/image_raw \\
        use_compressed:=false \\
        disable_odom:=false \\
        input_odom_topic:=/vio/odom \\
        input_frame:=camera

    # bag 재생
    ros2 bag play <corridor_with_vio.db3> --clock

Usage:
    ros2 launch paddleocr_ros corridor_text.launch.py
    ros2 launch paddleocr_ros corridor_text.launch.py dataset:=labroom
    ros2 launch paddleocr_ros corridor_text.launch.py config:=/abs/path/my.yaml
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

    pc_em = [
        config_path,
        {
            "use_sim_time": True,
            "topic_root": "",
            "media_path": media_path,
            "image_file": "irat_sm.tga",
        },
    ]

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
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "dataset", default_value="corridor",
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
