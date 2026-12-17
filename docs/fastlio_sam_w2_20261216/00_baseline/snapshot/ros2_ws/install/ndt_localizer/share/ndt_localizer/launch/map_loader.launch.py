from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    map_name = LaunchConfiguration("map_name")
    map_file = LaunchConfiguration("map_file")
    map_topic = LaunchConfiguration("map_topic")

    return LaunchDescription([
        DeclareLaunchArgument("map_name", default_value=""),
        DeclareLaunchArgument("map_file", default_value=""),
        DeclareLaunchArgument("map_topic", default_value="/global_laser_cloud_map"),
        Node(
            package="ndt_localizer",
            executable="map_loader",
            name="map_loader",
            output="screen",
            parameters=[{
                "map_name": map_name,
                "map_file": map_file,
                "map_topic": map_topic,
            }],
        ),
    ])
