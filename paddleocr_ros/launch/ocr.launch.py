"""PaddleOCR launch: ocr_node + bridge_node.

Portability: the config path is resolved relative to this launch file so the
launch does NOT depend on any particular sourcing order beyond the file being
reachable (either via `ros2 launch paddleocr_ros ocr.launch.py` when installed,
or via direct file path).

Arguments:
    device             - gpu (default) / cpu / npu
    image_topic        - camera input topic for both ocr_node and bridge_node
    use_compressed     - true (default): subscribe to sensor_msgs/CompressedImage.
                         false: subscribe to sensor_msgs/Image (e.g. D435i live).
    disable_odom       - true (default): bridge_node skips odom; main_vo owns /odom
    input_frame        - odom frame interpretation ("camera" or "robot"), only
                         meaningful if disable_odom=false
    input_odom_topic   - only meaningful if disable_odom=false
    params_file        - explicit override for the YAML file (absolute path)

Usage:
    ros2 launch paddleocr_ros ocr.launch.py
    ros2 launch paddleocr_ros ocr.launch.py device:=cpu
    ros2 launch paddleocr_ros ocr.launch.py image_topic:=/camera/image_raw
    ros2 launch paddleocr_ros ocr.launch.py disable_odom:=false \\
        input_odom_topic:=/vio/odom input_frame:=camera
    # D435i 직접 촬영(raw Image) + VIO odom
    ros2 launch paddleocr_ros ocr.launch.py \\
        image_topic:=/camera/camera/color/image_raw \\
        use_compressed:=false \\
        disable_odom:=false input_odom_topic:=/vio/odom
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


_LAUNCH_DIR = os.path.dirname(os.path.realpath(__file__))
_CONFIG_DIR = os.path.abspath(os.path.join(_LAUNCH_DIR, os.pardir, "config"))
_DEFAULT_PARAMS = os.path.join(_CONFIG_DIR, "ocr_params.yaml")


def launch_setup(context, *args, **kwargs):
    params_file = LaunchConfiguration("params_file").perform(context).strip()
    if not params_file:
        params_file = _DEFAULT_PARAMS

    return [
        Node(
            package="paddleocr_ros",
            executable="ocr_node",
            name="ocr_node",
            parameters=[
                params_file,
                {
                    "device": LaunchConfiguration("device"),
                    "image_topic": LaunchConfiguration("image_topic"),
                    "use_compressed": LaunchConfiguration("use_compressed"),
                    "use_sim_time": True,
                },
            ],
            output="screen",
        ),
        Node(
            package="paddleocr_ros",
            executable="bridge_node",
            name="paddleocr_ratslam_bridge",
            parameters=[
                params_file,
                {
                    "image_topic": LaunchConfiguration("image_topic"),
                    "use_compressed": LaunchConfiguration("use_compressed"),
                    "disable_odom": LaunchConfiguration("disable_odom"),
                    "input_frame": LaunchConfiguration("input_frame"),
                    "input_odom_topic": LaunchConfiguration(
                        "input_odom_topic"
                    ),
                    "use_sim_time": True,
                },
            ],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("device", default_value="gpu"),
        DeclareLaunchArgument(
            "image_topic", default_value="/camera/image/compressed"
        ),
        DeclareLaunchArgument("use_compressed", default_value="true"),
        DeclareLaunchArgument("disable_odom", default_value="true"),
        DeclareLaunchArgument("input_frame", default_value="camera"),
        DeclareLaunchArgument("input_odom_topic", default_value="/vio/odom"),
        DeclareLaunchArgument(
            "params_file", default_value="",
            description=(
                "Explicit path to a parameter YAML. Defaults to the bundled "
                "ocr_params.yaml resolved relative to this launch file."
            ),
        ),
        OpaqueFunction(function=launch_setup),
    ])
