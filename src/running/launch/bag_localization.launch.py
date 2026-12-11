"""Replay a recorded Fairy/DETA100 bag through the real-vehicle NDT pipeline."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def _include(package_name, launch_file_name, launch_arguments=None):
    launch_path = os.path.join(
        get_package_share_directory(package_name), "launch", launch_file_name
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path),
        launch_arguments=(launch_arguments or {}).items(),
    )


def _validate_bag_path(context):
    if IfCondition(LaunchConfiguration("play_bag")).evaluate(context):
        path = LaunchConfiguration("bag_path").perform(context)
        if not os.path.exists(path):
            raise ValueError(f"Bag path does not exist: {path}")
    return []


def generate_launch_description():
    rviz_path = os.path.join(
        get_package_share_directory("common"), "rviz", "localization.rviz"
    )

    bag_player = ExecuteProcess(
        cmd=[
            "ros2", "bag", "play", LaunchConfiguration("bag_path"),
            "--clock", "--rate", LaunchConfiguration("playback_rate"),
            # The bag stores this exact topic name. Do not filter for the
            # legacy /rslidar_points alias or the Fairy cloud will not play.
            "--topics", "/ins/raw", "/rslidar_points_fairy",
        ],
        output="screen",
        condition=IfCondition(LaunchConfiguration("play_bag")),
    )

    localization_nodes = [
        # Match localization.launch.py sensor, TF, preprocessing and NDT setup;
        # replace only the live sensor drivers with rosbag playback.
        _include("common", "veh_model.launch.py"),
        _include("common", "sensors_static_tf.launch.py"),
        _include("deta100_process", "deta100_process.launch.py"),
        _include("lidar_preprocess", "single_lidar_preprocess.launch.py"),
        _include("ndt_localizer", "map_loader.launch.py", {
            "map_file": LaunchConfiguration("map_file"),
        }),
        _include("ndt_localizer", "ndt_localizer_core.launch.py", {
            "map_file": LaunchConfiguration("map_file"),
            "use_gnss": LaunchConfiguration("use_gnss"),
            "initial_heading_target_file": LaunchConfiguration(
                "initial_heading_target_file"
            ),
            "map_voxel_leaf_size": LaunchConfiguration("map_voxel_leaf_size"),
            "voxel_leaf_size": LaunchConfiguration("scan_voxel_leaf_size"),
            "max_iterations": LaunchConfiguration("ndt_max_iterations"),
            "converged_param_transform_probability": LaunchConfiguration(
                "min_ndt_score"
            ),
        }),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz",
            output="screen",
            arguments=["-d", rviz_path],
            condition=IfCondition(LaunchConfiguration("show_localization_rviz")),
        ),
        TimerAction(period=3.0, actions=[bag_player]),
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            "bag_path",
            default_value=os.path.expanduser(
                "~/ros2_ws/src/bag/record_20261113_174623"
            ),
        ),
        DeclareLaunchArgument("playback_rate", default_value="1.0"),
        DeclareLaunchArgument("play_bag", default_value="true"),
        DeclareLaunchArgument(
            "map_file", description="Absolute path to the PCD map for this bag."
        ),
        DeclareLaunchArgument(
            "use_gnss", default_value="true",
            description="Use GNSS metadata/recovery when available; falls back to RViz manual init if metadata is absent.",
        ),
        DeclareLaunchArgument(
            "initial_heading_target_file", default_value="",
            description="Optional GPS heading target TXT. Leave empty to click-and-drag 2D Pose Estimate in RViz.",
        ),
        DeclareLaunchArgument("min_ndt_score", default_value="3.0"),
        DeclareLaunchArgument("ndt_max_iterations", default_value="30"),
        DeclareLaunchArgument("scan_voxel_leaf_size", default_value="0.5"),
        DeclareLaunchArgument("map_voxel_leaf_size", default_value="0.5"),
        DeclareLaunchArgument("show_localization_rviz", default_value="true"),
        OpaqueFunction(function=_validate_bag_path),
        RegisterEventHandler(
            OnProcessExit(
                target_action=bag_player,
                on_exit=lambda event, context: (
                    [] if event.returncode == 0 else [
                        Shutdown(reason=f"Bag playback failed (exit {event.returncode})")
                    ]
                ),
            )
        ),
        GroupAction([
            # Keep timers, TF lookups and RViz on the bag's /clock timeline.
            SetParameter(name="use_sim_time", value=True),
            *localization_nodes,
        ]),
    ])
