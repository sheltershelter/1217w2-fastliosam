"""Build a map from recorded Fairy point clouds and DETA100 raw messages."""

import os
import xml.etree.ElementTree as ET
from datetime import datetime
from zoneinfo import ZoneInfo

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node


def _include(package_name, launch_file_name, launch_arguments=None):
    launch_path = os.path.join(
        get_package_share_directory(package_name), "launch", launch_file_name
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path),
        launch_arguments=(launch_arguments or {}).items(),
    )


def _raised_vehicle_description():
    urdf_path = os.path.join(
        get_package_share_directory("common"), "urdf", "veh_model.urdf"
    )
    tree = ET.parse(urdf_path)
    origin = tree.find("./link[@name='veh']/visual/origin")
    if origin is None:
        raise ValueError("Vehicle URDF has no visual origin for link 'veh'")
    xyz = [float(value) for value in origin.attrib["xyz"].split()]
    xyz[2] += 10.0
    origin.set("xyz", " ".join(str(value) for value in xyz))
    return ET.tostring(tree.getroot(), encoding="unicode")


def _validate_bag_path(context):
    path = LaunchConfiguration("bag_path").perform(context)
    if not os.path.exists(path):
        raise ValueError(f"Bag path does not exist: {path}")
    return []


def generate_launch_description():
    rviz_path = os.path.join(
        get_package_share_directory("common"), "rviz", "bag_slam_ros2.rviz"
    )
    bag_player = ExecuteProcess(
        cmd=[
            "ros2", "bag", "play", LaunchConfiguration("bag_path"),
            "--clock", "10.0",
            "--rate", LaunchConfiguration("playback_rate"),
            "--topics", "/ins/raw", "/rslidar_points", "/rslidar_points_fairy",
            "--remap", "/rslidar_points:=/rslidar_points_fairy",
        ],
        output="screen",
    )
    save_map = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("map_saver"),
                "launch", "map_saver.launch.py",
            )
        ),
        launch_arguments={
            "point_cloud_topic": "/laser_cloud_surround",
            "target_frame": "map",
            "require_gnss": "false",
            "use_external_calibration": "true",
            "save_timeout_sec": "30.0",
            "map_dir": LaunchConfiguration("map_dir"),
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "bag_path", description="Path to the recorded ROS 2 bag (required)"
            ),
            OpaqueFunction(function=_validate_bag_path),
            DeclareLaunchArgument(
                "playback_rate", default_value="1.0",
                description="ROS bag playback speed; use 0.5 when processing falls behind",
            ),
            DeclareLaunchArgument(
                "use_imu", default_value="true",
                description="Use DETA100 IMU data in LeGO-LOAM (true/false)",
            ),
            DeclareLaunchArgument(
                "global_map_leaf_size", default_value="0.2",
                description="Voxel size in meters for published global point-cloud maps",
            ),
            DeclareLaunchArgument(
                "map_dir",
                default_value=PathJoinSubstitution([
                    os.path.expanduser("~"), "ros2_ws", "src", "map",
                    datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y-%m-%d"),
                ]),
                description="Directory for the saved PCD and config.yaml.",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": _raised_vehicle_description()}],
            ),
            _include("lidar_preprocess", "static_tf_pub.launch.py"),
            _include("deta100_process", "deta100_process.launch.py"),
            DeclareLaunchArgument(
                "use_autoware_scan_ground_filter", default_value="true",
                description="Use ray-based ground segmentation before dynamic filtering.",
            ),
            DeclareLaunchArgument(
                "ground_voxel_leaf_size", default_value="0.22",
                description="Ground voxel leaf size (m) for SLAM preprocessing.",
            ),
            DeclareLaunchArgument(
                "filter_ground_in_dynamic_cells", default_value="true",
                description="Exclude ground candidates in current dynamic cells from the static map.",
            ),
            DeclareLaunchArgument(
                "dynamic_ground_dilation_cells", default_value="1",
                description="Cell dilation radius around dynamic cells when filtering ground points.",
            ),
            _include("lidar_preprocess", "single_lidar_preprocess.launch.py", {
                "use_autoware_scan_ground_filter": LaunchConfiguration("use_autoware_scan_ground_filter"),
                "ground_voxel_leaf_size": LaunchConfiguration("ground_voxel_leaf_size"),
            }),
            _include("lidar_preprocess", "dynamic_filter.launch.py", {
                "filter_ground_in_dynamic_cells": LaunchConfiguration("filter_ground_in_dynamic_cells"),
                "dynamic_ground_dilation_cells": LaunchConfiguration("dynamic_ground_dilation_cells"),
            }),
            Node(
                package="running",
                executable="gnss_map_keypoint_recorder.py",
                name="gnss_map_keypoint_recorder",
                output="screen",
                parameters=[{"use_sim_time": True}],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory("lego_loam"),
                        "launch", "run.launch.py",
                    )
                ),
                launch_arguments={
                    "global_map_leaf_size": LaunchConfiguration("global_map_leaf_size"),
                    "imu_topic": PythonExpression([
                        "'/imu/raw_data' if '", LaunchConfiguration("use_imu"),
                        "'.lower() == 'true' else '/unused_imu_for_slam'",
                    ]),
                }.items(),
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz",
                output="screen",
                arguments=["-d", rviz_path],
                parameters=[{"use_sim_time": True}],
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=bag_player,
                    on_exit=lambda event, context: (
                        [TimerAction(period=8.0, actions=[save_map])]
                        if event.returncode == 0
                        else [Shutdown(reason=f"Bag playback failed (exit {event.returncode})")]
                    ),
                )
            ),
            TimerAction(period=3.0, actions=[bag_player]),
        ]
    )
