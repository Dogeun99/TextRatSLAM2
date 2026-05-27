"""Text-based SLAM launch for indoor corridor bags WITHOUT pre-computed VIO.

Launches ratslam_pc + ratslam_em + ratslam_vo:
    - ratslam_lv (SAD view template) is replaced by paddleocr_ros's bridge_node
      which publishes /view_template directly.
    - ratslam_vo IS launched because this variant assumes a raw bag that only
      provides camera frames (no /vio/odom) — main_vo computes intensity-shift
      odometry from the image stream.

Default dataset is 'corridor'. Swap with `dataset:=...` for any bag that
likewise lacks /odom but matches the 640x480 D435i family.

Portability: config path is resolved relative to this launch file; media_path
comes from ament_index (ratslam package). No paddleocr_ros dependency at
runtime — this launch works in a shell that only sourced rolling_ws_1.

★ 주의 ★
  main_vo는 sensor_msgs/CompressedImage를 구독한다. D435i raw bag에는
  sensor_msgs/Image가 들어있으므로, 이 launch와 별도로 터미널에서
  image_transport republish를 실행해야 한다:

      ros2 run image_transport republish \\
          raw in:=/camera/camera/color/image_raw \\
          compressed out:=/camera/image/compressed

  (main_vo가 구독하는 기본 토픽은 {topic_root}/camera/image/compressed 이며
  본 launch는 topic_root=""로 설정하므로 /camera/image/compressed 에 맞추면 됨)

Companion launch (must be started in other shells):
    # OCR + bridge (VIO 비활성 — main_vo가 /odom 담당)
    ros2 launch paddleocr_ros ocr.launch.py \\
        image_topic:=/camera/camera/color/image_raw \\
        use_compressed:=false \\
        disable_odom:=true

Usage:
    ros2 launch paddleocr_ros corridor_vo_text.launch.py
    ros2 launch paddleocr_ros corridor_vo_text.launch.py dataset:=labroom
    ros2 launch paddleocr_ros corridor_vo_text.launch.py config:=/abs/path/my.yaml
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
