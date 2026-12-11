from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    config_file = PathJoinSubstitution([
        FindPackageShare("serial_unpack"),
        "config",
        "config.yaml",
    ])

    return LaunchDescription([
        Node(
            package="serial_unpack",
            executable="serial_unpack",
            name="serial_unpack",
            output="screen",
            parameters=[config_file],
        ),
    ])
