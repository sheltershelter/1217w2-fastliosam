from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _include(package_name, launch_file_name):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare(package_name), "launch", launch_file_name]
            )
        )
    )


def generate_launch_description():
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("common"), "rviz", "map_calibration.rviz"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("map_name", default_value=""),
            DeclareLaunchArgument("map_topic", default_value="/global_laser_cloud_map"),
            DeclareLaunchArgument("is_bag", default_value="false"),
            _include("common", "veh_model.launch.py"),
            _include("common", "sensors_static_tf.launch.py"),
            _include("lidar_preprocess", "single_lidar_preprocess.launch.py"),
            Node(
                package="common",
                executable="map_calibration",
                name="map_calibration",
                output="screen",
                parameters=[
                    {
                        "map_name": LaunchConfiguration("map_name"),
                        "map_topic": LaunchConfiguration("map_topic"),
                    }
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz",
                output="screen",
                arguments=["-d", rviz_config],
            ),
        ]
    )
