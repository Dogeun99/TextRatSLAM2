from glob import glob

from setuptools import setup

package_name = "paddleocr_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        # Bundle every YAML in config/ so new datasets don't need setup.py edits.
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        # Bundle every Python launch in launch/. The old XML launches have
        # been retired in favor of portable .launch.py equivalents.
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="asmr",
    maintainer_email="asmr@todo.todo",
    description="PaddleOCR text recognition for ROS2 with OpenRatSLAM2 bridge",
    license="MIT",
    entry_points={
        "console_scripts": [
            "ocr_node = paddleocr_ros.ocr_node:main",
            "bridge_node = paddleocr_ros.bridge_node:main",
        ],
    },
)
