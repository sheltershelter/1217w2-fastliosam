import os
from datetime import datetime
from pathlib import Path
from zoneinfo import ZoneInfo

import yaml
from launch.logging import launch_config

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node


def _include(package_name, launch_file_name, launch_arguments=None):
    package_share = get_package_share_directory(package_name)
    launch_path = os.path.join(package_share, "launch", launch_file_name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path),
        launch_arguments=(launch_arguments or {}).items(),
    )


def _online_lidar(context):
    # Limit retained scans for live mapping only. Leave the installed SDK
    # configuration and the reliable QoS used by the recorder unchanged.
    config = Path(LaunchConfiguration("config_path").perform(context))
    depth = int(LaunchConfiguration("slam_lidar_depth").perform(context))
    if depth < 1:
        raise ValueError("slam_lidar_depth must be positive")
    data = yaml.safe_load(config.read_text())
    for sensor in data["lidar"]:
        sensor["ros"]["ros_queue_length"] = depth
    runtime_config = Path(launch_config.log_dir) / "slam_rslidar.yaml"
    runtime_config.write_text(yaml.safe_dump(data, sort_keys=False))
    return [_include("rslidar_sdk", "start.py", {
        "show_rviz": "false", "config_path": str(runtime_config),
    })]


def generate_launch_description():
    rviz_path = os.path.join(
        get_package_share_directory("common"), "rviz", "slam_ros2.rviz"
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable(
                "FASTRTPS_DEFAULT_PROFILES_FILE",
                os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE") or os.path.join(
                    get_package_share_directory("running"), "config", "navigation_fastdds.xml"
                ),
            ),
            DeclareLaunchArgument("slam_lidar_depth", default_value="5"),
            DeclareLaunchArgument("config_path", default_value=os.path.join(
                get_package_share_directory("rslidar_sdk"), "config", "config.yaml"
            )),
            DeclareLaunchArgument("global_map_leaf_size", default_value="0.2"),
            DeclareLaunchArgument(
                "map_dir",
                default_value=PathJoinSubstitution([
                    os.path.expanduser("~"), "ros2_workspace", "src", "map",
                    datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y-%m-%d"),
                ]),
                description="Directory for the saved PCD and GNSS metadata.",
            ),
            DeclareLaunchArgument(
                "use_imu", default_value="true",
                description="Use DETA100 IMU data in LeGO-LOAM (true/false)",
            ),
            _include("common", "veh_model.launch.py"),
            _include("lidar_preprocess", "static_tf_pub.launch.py"),
            GroupAction(actions=[OpaqueFunction(function=_online_lidar)]),
            _include("deta100_ins", "ins_bringup.launch.py"),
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
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory("lego_loam"), "launch", "run.launch.py"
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
            # LeGO-LOAM declares point_cloud_topic for its raw scan input.
            # Pin the saver to the accumulated map in its own launch scope.
            GroupAction(actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(
                            get_package_share_directory("map_saver"),
                            "launch", "map_saver.launch.py"
                        )
                    ),
                    launch_arguments={
                        "point_cloud_topic": "/laser_cloud_surround",
                        "wait_for_save_trigger": "true",
                        "save_timeout_sec": "3600.0",
                        "map_dir": LaunchConfiguration("map_dir"),
                    }.items(),
                ),
            ]),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz",
                output="screen",
                arguments=["-d", rviz_path],
            ),
        ]
    )
