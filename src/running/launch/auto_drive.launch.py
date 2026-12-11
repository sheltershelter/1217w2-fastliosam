"""Start autonomous driving with the current Fairy and DETA100 sensor chain."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _include(package_name, launch_file_name, launch_arguments=None, **kwargs):
    package_share = get_package_share_directory(package_name)
    launch_path = os.path.join(package_share, "launch", launch_file_name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path),
        launch_arguments=(launch_arguments or {}).items(),
        **kwargs,
    )


def _rviz(context, rviz_path):
    remappings = []
    if IfCondition(LaunchConfiguration('global_clearance_auto')).evaluate(context):
        remappings.append(('/grid_cost_map/global_occupancy_grid_map', '/processed_map'))
    return [Node(package='rviz2', executable='rviz2', name='rviz', output='screen',
                 arguments=['-d', rviz_path], remappings=remappings)]


def generate_launch_description():
    rviz_path = os.path.join(
        get_package_share_directory("common"), "rviz", "control.rviz"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map_file",
                description="Absolute path to the PCD map (with optional GNSS config.yaml for GNSS recovery).",
            ),
            DeclareLaunchArgument("use_gnss", default_value="true",
                                  description="Use GNSS metadata/recovery when available; falls back to RViz manual init if metadata is absent."),
            DeclareLaunchArgument("initial_heading_target_file", default_value="",
                                  description="Optional TXT with one target GPS latitude, longitude pair. Leave empty to click-and-drag 2D Pose Estimate in RViz."),
            DeclareLaunchArgument("start_chassis", default_value="true"),
            DeclareLaunchArgument("global_clearance_auto", default_value="false",
                                  description="Apply automatic ground-supported clearance to the global map."),
            DeclareLaunchArgument("global_obstacle_replan", default_value="true",
                                  description="Score PCD obstacle candidates and replan around confirmed live obstacles."),
            DeclareLaunchArgument("can_interface", default_value=""),
            DeclareLaunchArgument("navigation_params_file", default_value=PathJoinSubstitution(
                [FindPackageShare("common"), "config", "scout_mini_navigation.yaml"])),
            _include("running", "localization.launch.py", {
                "map_file": LaunchConfiguration("map_file"),
                "use_gnss": LaunchConfiguration("use_gnss"),
                "initial_heading_target_file": LaunchConfiguration("initial_heading_target_file"),
                "show_localization_rviz": "false",
                "navigation_params_file": LaunchConfiguration("navigation_params_file"),
            }),
            _include("grid_cost_map", "start.launch.py", {
                "params_file": LaunchConfiguration("navigation_params_file"),
                "global_clearance_auto": LaunchConfiguration("global_clearance_auto"),
                "global_obstacle_replan": LaunchConfiguration("global_obstacle_replan"),
            }),
            _include("global_planning", "global_planning.launch.py", {
                "params_file": LaunchConfiguration("navigation_params_file"),
                "global_clearance_auto": LaunchConfiguration("global_clearance_auto"),
                "global_obstacle_replan": LaunchConfiguration("global_obstacle_replan"),
            }),
            _include("local_planning", "local_planning.launch.py", {
                "params_file": LaunchConfiguration("navigation_params_file"),
            }),
            _include("tracking", "tracking.launch.py", {
                "params_file": LaunchConfiguration("navigation_params_file"),
            }),
            _include("scout_mini_base", "scout_mini.launch.py", {
                "can_interface": LaunchConfiguration("can_interface"),
                "params_file": LaunchConfiguration("navigation_params_file"),
            }, condition=IfCondition(LaunchConfiguration("start_chassis"))),
            OpaqueFunction(function=_rviz, args=[rviz_path]),
        ]
    )
