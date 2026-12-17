from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("imu_topic_name", default_value="/imu/raw_data"),
            DeclareLaunchArgument("point_num", default_value="200"),
            DeclareLaunchArgument("gravity", default_value="9.81"),
            Node(
                package="common",
                executable="imu_calibration",
                name="imu_calibration",
                output="screen",
                parameters=[
                    {
                        "imu_topic_name": LaunchConfiguration("imu_topic_name"),
                        "point_num": ParameterValue(
                            LaunchConfiguration("point_num"), value_type=int
                        ),
                        "gravity": ParameterValue(
                            LaunchConfiguration("gravity"), value_type=float
                        ),
                    }
                ],
            ),
        ]
    )
