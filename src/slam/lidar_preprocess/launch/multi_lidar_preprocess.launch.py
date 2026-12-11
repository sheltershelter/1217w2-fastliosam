from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    staticyaml_dir = PathJoinSubstitution(
        [FindPackageShare("lidar_preprocess"), "config", "static_params.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "staticyaml_dir", default_value=staticyaml_dir
            ),
            DeclareLaunchArgument("isMultiLidar", default_value="true"),
            Node(
                package="lidar_preprocess",
                executable="lidar_preprocess",
                name="lidar_preprocess",
                output="screen",
                parameters=[
                    {
                        "staticyaml_dir": LaunchConfiguration("staticyaml_dir"),
                        "isMultiLidar": ParameterValue(
                            LaunchConfiguration("isMultiLidar"), value_type=bool
                        ),
                    }
                ],
            ),
        ]
    )
