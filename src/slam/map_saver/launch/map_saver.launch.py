import os
from datetime import datetime
from zoneinfo import ZoneInfo

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "point_cloud_topic", default_value="/laser_cloud_surround"
            ),
            DeclareLaunchArgument("gnss_origin_topic", default_value="/gnss_origin"),
            DeclareLaunchArgument("target_frame", default_value="map"),
            DeclareLaunchArgument("require_gnss", default_value="true"),
            DeclareLaunchArgument("save_timeout_sec", default_value="60.0"),
            DeclareLaunchArgument("wait_for_save_trigger", default_value="false"),
            DeclareLaunchArgument("gnss_topic", default_value="/gnss"),
            DeclareLaunchArgument("sample_step_m", default_value="2.0"),
            DeclareLaunchArgument("max_calibration_points", default_value="50"),
            DeclareLaunchArgument("min_calibration_points", default_value="5"),
            DeclareLaunchArgument("min_calibration_baseline_m", default_value="8.0"),
            DeclareLaunchArgument("max_calibration_rmse_m", default_value="0.35"),
            DeclareLaunchArgument("use_external_calibration", default_value="false"),
            DeclareLaunchArgument(
                "allow_manual_only_save",
                default_value=LaunchConfiguration("wait_for_save_trigger"),
            ),
            DeclareLaunchArgument(
                "map_dir",
                default_value=os.path.join(
                    os.path.expanduser("~"), "ros2_workspace", "src", "map",
                    datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y-%m-%d"),
                ),
            ),
            Node(
                package="map_saver",
                executable="map_saver",
                name="map_saver",
                output="screen",
                parameters=[
                    {
                        "point_cloud_topic": LaunchConfiguration("point_cloud_topic"),
                        "gnss_origin_topic": LaunchConfiguration("gnss_origin_topic"),
                        "target_frame": LaunchConfiguration("target_frame"),
                        "require_gnss": ParameterValue(
                            LaunchConfiguration("require_gnss"), value_type=bool
                        ),
                        "save_timeout_sec": ParameterValue(
                            LaunchConfiguration("save_timeout_sec"), value_type=float
                        ),
                        "wait_for_save_trigger": ParameterValue(
                            LaunchConfiguration("wait_for_save_trigger"), value_type=bool
                        ),
                        "gnss_topic": LaunchConfiguration("gnss_topic"),
                        "sample_step_m": ParameterValue(
                            LaunchConfiguration("sample_step_m"), value_type=float
                        ),
                        "max_calibration_points": ParameterValue(
                            LaunchConfiguration("max_calibration_points"), value_type=int
                        ),
                        "min_calibration_points": ParameterValue(
                            LaunchConfiguration("min_calibration_points"), value_type=int
                        ),
                        "min_calibration_baseline_m": ParameterValue(
                            LaunchConfiguration("min_calibration_baseline_m"), value_type=float
                        ),
                        "max_calibration_rmse_m": ParameterValue(
                            LaunchConfiguration("max_calibration_rmse_m"), value_type=float
                        ),
                        "use_external_calibration": ParameterValue(
                            LaunchConfiguration("use_external_calibration"), value_type=bool
                        ),
                        "allow_manual_only_save": ParameterValue(
                            LaunchConfiguration("allow_manual_only_save"), value_type=bool
                        ),
                        "map_dir": LaunchConfiguration("map_dir"),
                    }
                ],
            ),
        ]
    )
