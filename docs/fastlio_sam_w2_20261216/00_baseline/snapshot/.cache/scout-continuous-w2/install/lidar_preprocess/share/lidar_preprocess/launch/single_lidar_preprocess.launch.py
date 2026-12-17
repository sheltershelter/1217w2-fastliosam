from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml


def _node(context):
    params_file = LaunchConfiguration("navigation_params_file").perform(context)
    parameters = {
        "staticyaml_dir": LaunchConfiguration("staticyaml_dir"),
        "isMultiLidar": ParameterValue(LaunchConfiguration("isMultiLidar"), value_type=bool),
        "parallel_filters": ParameterValue(LaunchConfiguration("parallel_filters"), value_type=bool),
    }
    if params_file:
        config = yaml.safe_load(Path(params_file).read_text())
        overrides = config.get("/lidar_preprocess", {}).get("ros__parameters", {})
        for name in ("ground_voxel_leaf_size", "use_autoware_scan_ground_filter", "publish_legacy_ndt_cloud"):
            if name in overrides:
                parameters[name] = overrides[name]
    use_scan = LaunchConfiguration("use_autoware_scan_ground_filter").perform(context).strip().lower()
    if use_scan:
        if use_scan not in ("true", "false"):
            raise ValueError("use_autoware_scan_ground_filter must be true or false")
        parameters["use_autoware_scan_ground_filter"] = use_scan == "true"
    ground_leaf = LaunchConfiguration("ground_voxel_leaf_size").perform(context).strip()
    if ground_leaf:
        parameters["ground_voxel_leaf_size"] = float(ground_leaf)
    return [Node(
        package="lidar_preprocess",
        executable="lidar_preprocess",
        name="lidar_preprocess",
        output="screen",
        parameters=[parameters],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("staticyaml_dir", default_value=PathJoinSubstitution(
            [FindPackageShare("lidar_preprocess"), "config", "static_params.yaml"])),
        DeclareLaunchArgument("isMultiLidar", default_value="false"),
        DeclareLaunchArgument("parallel_filters", default_value="true"),
        DeclareLaunchArgument("navigation_params_file", default_value=""),
        DeclareLaunchArgument("use_autoware_scan_ground_filter", default_value=""),
        DeclareLaunchArgument("ground_voxel_leaf_size", default_value=""),
        OpaqueFunction(function=_node),
    ])
