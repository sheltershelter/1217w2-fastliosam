"""Start the Fairy LiDAR and DETA100 INS, and record their ROS topics.

Usage::

    ros2 launch running record.launch.py
    ros2 launch running record.launch.py bag_dir:=/data/bags/sensors
"""

import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _include(package_name, launch_file_name, launch_arguments=None):
    launch_path = os.path.join(
        get_package_share_directory(package_name), "launch", launch_file_name
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path),
        launch_arguments=(launch_arguments or {}).items(),
    )


def generate_launch_description():
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    def start_recorder(context):
        bag_dir = LaunchConfiguration("bag_dir").perform(context)
        os.makedirs(os.path.dirname(os.path.abspath(bag_dir)), exist_ok=True)
        return [
            ExecuteProcess(
                cmd=[
                    "ros2", "bag", "record", "-s", "sqlite3",
                    "-o", bag_dir,
                    "/rslidar_points_fairy",
                    "/ins/raw",
                    "/ins/bytes",
                    "/ins/imu",
                    "/ins/odometry",
                    "/ins/pose",
                    "/imu/raw_data",
                    "/odom_by_imu_gnss",
                    "/gnss",
                ],
                output="screen",
            )
        ]

    return LaunchDescription([
        DeclareLaunchArgument(
            "bag_dir",
            default_value=os.path.join(
                os.path.expanduser("~"), "ros2_ws", "bags", f"sensors_{timestamp}"
            ),
            description="Output directory/name for the rosbag2 recording.",
        ),
        DeclareLaunchArgument(
            "log_gps_heading", default_value="true",
            description="Print INS GPS position and heading in the terminal.",
        ),
        DeclareLaunchArgument(
            "log_imu", default_value="true",
            description="Print INS attitude, angular velocity and acceleration.",
        ),
        DeclareLaunchArgument(
            "log_imu_interval_sec", default_value="1.0",
            description="Interval between IMU terminal messages in seconds.",
        ),
        _include("rslidar_sdk", "start.py", {"show_rviz": "false"}),
        _include("deta100_ins", "ins_bringup.launch.py", {
            "log_gps_heading": LaunchConfiguration("log_gps_heading"),
            "log_imu": LaunchConfiguration("log_imu"),
            "log_imu_interval_sec": LaunchConfiguration("log_imu_interval_sec"),
        }),
        _include("deta100_process", "deta100_process.launch.py"),
        OpaqueFunction(function=start_recorder),
    ])
