from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("resolution", default_value="0.4"),
            DeclareLaunchArgument("width", default_value="80.0"),
            DeclareLaunchArgument("occupancy_threshold", default_value="0.750"),
            DeclareLaunchArgument("beam_num", default_value="720"),
            DeclareLaunchArgument("leaf_size", default_value="0.8"),
            DeclareLaunchArgument("log_odds_increase", default_value="0.08"),
            DeclareLaunchArgument("log_odds_decrease", default_value="0.25"),
            DeclareLaunchArgument(
                "input_pointcloud_topic",
                default_value="/all_lidars_preprocessed_without_ground_ros",
            ),
            DeclareLaunchArgument(
                "input_pointcloud_ground_topic",
                default_value="/all_lidars_preprocessed_ground_ros",
            ),
            DeclareLaunchArgument("input_odom_topic", default_value="/odom_by_imu_gnss"),
            DeclareLaunchArgument("doMurgeTheGroundPoints", default_value="true"),
            DeclareLaunchArgument("doExtraHighPointFilter", default_value="false"),
            DeclareLaunchArgument("extraHighPointThreshold", default_value="1.00"),
            DeclareLaunchArgument("filter_ground_in_dynamic_cells", default_value="true"),
            DeclareLaunchArgument("dynamic_ground_dilation_cells", default_value="1"),
            Node(
                package="lidar_preprocess",
                executable="dynamic_filter",
                name="dynamic_filter",
                output="screen",
                parameters=[
                    {
                        "resolution": ParameterValue(
                            LaunchConfiguration("resolution"), value_type=float
                        ),
                        "width": ParameterValue(
                            LaunchConfiguration("width"), value_type=float
                        ),
                        "occupancy_threshold": ParameterValue(
                            LaunchConfiguration("occupancy_threshold"), value_type=float
                        ),
                        "beam_num": ParameterValue(
                            LaunchConfiguration("beam_num"), value_type=int
                        ),
                        "leaf_size": ParameterValue(
                            LaunchConfiguration("leaf_size"), value_type=float
                        ),
                        "log_odds_increase": ParameterValue(
                            LaunchConfiguration("log_odds_increase"), value_type=float
                        ),
                        "log_odds_decrease": ParameterValue(
                            LaunchConfiguration("log_odds_decrease"), value_type=float
                        ),
                        "input_pointcloud_topic": LaunchConfiguration(
                            "input_pointcloud_topic"
                        ),
                        "input_pointcloud_ground_topic": LaunchConfiguration(
                            "input_pointcloud_ground_topic"
                        ),
                        "input_odom_topic": LaunchConfiguration("input_odom_topic"),
                        "doMurgeTheGroundPoints": ParameterValue(
                            LaunchConfiguration("doMurgeTheGroundPoints"),
                            value_type=bool,
                        ),
                        "doExtraHighPointFilter": ParameterValue(
                            LaunchConfiguration("doExtraHighPointFilter"),
                            value_type=bool,
                        ),
                        "extraHighPointThreshold": ParameterValue(
                            LaunchConfiguration("extraHighPointThreshold"),
                            value_type=float,
                        ),
                        "filter_ground_in_dynamic_cells": ParameterValue(
                            LaunchConfiguration("filter_ground_in_dynamic_cells"), value_type=bool
                        ),
                        "dynamic_ground_dilation_cells": ParameterValue(
                            LaunchConfiguration("dynamic_ground_dilation_cells"), value_type=int
                        ),
                    }
                ],
            ),
        ]
    )
