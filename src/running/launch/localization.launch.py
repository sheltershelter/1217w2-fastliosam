"""Start single-LiDAR localization with the Fairy and DETA100 sensors."""

import os
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(package_name, launch_file_name, launch_arguments=None):
    launch_path = os.path.join(
        get_package_share_directory(package_name), "launch", launch_file_name
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path),
        launch_arguments=(launch_arguments or {}).items(),
    )


def _ndt(context):
    navigation_params = LaunchConfiguration("navigation_params_file").perform(context)
    arguments = {
        "map_file": LaunchConfiguration("map_file"),
        "use_gnss": LaunchConfiguration("use_gnss"),
        "initial_heading_target_file": LaunchConfiguration("initial_heading_target_file"),
        "map_voxel_leaf_size": LaunchConfiguration("map_voxel_leaf_size"),
        "voxel_leaf_size": LaunchConfiguration("scan_voxel_leaf_size"),
        "max_iterations": LaunchConfiguration("ndt_max_iterations"),
        "converged_param_transform_probability": LaunchConfiguration("min_ndt_score"),
    }
    if navigation_params:
        config = yaml.safe_load(Path(navigation_params).read_text())
        preprocess = config.get("/lidar_preprocess", {}).get("ros__parameters", {})
        if preprocess.get("publish_legacy_ndt_cloud"):
            arguments["current_points_topic"] = "/all_lidars_preprocessed_ndt_ros"
    return [_include("ndt_localizer", "ndt_localizer_core.launch.py", arguments)]


def generate_launch_description():
    rviz_path = os.path.join(
        get_package_share_directory("common"), "rviz", "localization.rviz"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("map_voxel_leaf_size", default_value="0.5"),
            DeclareLaunchArgument("scan_voxel_leaf_size", default_value="0.5"),
            DeclareLaunchArgument("ndt_max_iterations", default_value="30"),
            DeclareLaunchArgument("min_ndt_score", default_value="3.0"),
            DeclareLaunchArgument("map_file", default_value="",
                                  description="Absolute path to the PCD map."),
            DeclareLaunchArgument("use_gnss", default_value="true",
                                  description="Use GNSS metadata/recovery when available; falls back to RViz manual init if metadata is absent."),
            DeclareLaunchArgument("initial_heading_target_file", default_value="",
                                  description="Optional TXT with one target GPS latitude, longitude pair. Leave empty to click-and-drag 2D Pose Estimate in RViz."),
            DeclareLaunchArgument("show_localization_rviz", default_value="true"),
            DeclareLaunchArgument("navigation_params_file", default_value=""),
            _include("common", "veh_model.launch.py"),
            _include("common", "sensors_static_tf.launch.py"),
            _include("rslidar_sdk", "start.py", {"show_rviz": "false"}),
            _include("deta100_ins", "ins_bringup.launch.py"),
            _include("deta100_process", "deta100_process.launch.py"),
            _include("lidar_preprocess", "single_lidar_preprocess.launch.py", {
                "navigation_params_file": LaunchConfiguration("navigation_params_file"),
            }),
            _include("ndt_localizer", "map_loader.launch.py", {
                "map_file": LaunchConfiguration("map_file"),
            }),
            OpaqueFunction(function=_ndt),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz",
                output="screen",
                arguments=["-d", rviz_path],
                condition=IfCondition(LaunchConfiguration("show_localization_rviz")),
            ),
        ]
    )
