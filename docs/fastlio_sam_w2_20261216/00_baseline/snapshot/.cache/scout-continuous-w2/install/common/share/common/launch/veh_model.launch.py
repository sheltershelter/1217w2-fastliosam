import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def _read_text(package_name, relative_path):
    package_share = get_package_share_directory(package_name)
    with open(os.path.join(package_share, relative_path), "r", encoding="utf-8") as stream:
        return stream.read()


def generate_launch_description():
    robot_description = _read_text("common", os.path.join("urdf", "veh_model.urdf"))

    return LaunchDescription(
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
        ]
    )
