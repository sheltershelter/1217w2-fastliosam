"""Replay a bag through the INS, lidar preprocessing, and dynamic filter."""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(package_name, launch_file_name, launch_arguments=None):
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource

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


def generate_launch_description():
    rviz_path = os.path.join(
        get_package_share_directory("running"), "rviz", "slam_without_legoloam.rviz"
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

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "bag_path", default_value="/home/jiefan/Downloads/ins_fairy_005"
            ),
            DeclareLaunchArgument(
                "playback_rate",
                default_value="1.0",
                description="Bag playback rate; use 0.5 if processing falls behind",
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
                package="rviz2",
                executable="rviz2",
                name="rviz",
                output="screen",
                arguments=["-d", rviz_path],
                parameters=[{"use_sim_time": True}],
            ),
            TimerAction(period=3.0, actions=[bag_player]),
        ]
    )
