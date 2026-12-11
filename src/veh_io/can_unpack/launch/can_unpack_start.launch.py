from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    can0_port_name = LaunchConfiguration("can0_port_name")
    can1_port_name = LaunchConfiguration("can1_port_name")
    cmd_topic_name = LaunchConfiguration("cmd_topic_name")

    return LaunchDescription([
        DeclareLaunchArgument("cmd_topic_name", default_value="/cmd_XUV25B"),
        DeclareLaunchArgument("can0_port_name", default_value="can0"),
        DeclareLaunchArgument("can1_port_name", default_value="can1"),
        Node(
            package="veh_io_can_unpack",
            executable="can_unpack",
            name="can_unpack",
            output="screen",
            parameters=[{
                "can0_port_name": can0_port_name,
                "can1_port_name": can1_port_name,
            }],
            remappings=[
                ("/cmd_XUV25B", cmd_topic_name),
            ],
        ),
        Node(
            package="veh_io_can_unpack",
            executable="imu_gnss_process",
            name="imu_gnss_process",
            output="screen",
        ),
    ])
