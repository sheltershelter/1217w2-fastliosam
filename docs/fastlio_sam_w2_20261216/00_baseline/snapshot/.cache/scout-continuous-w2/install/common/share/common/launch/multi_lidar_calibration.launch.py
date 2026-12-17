from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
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
        [FindPackageShare("common"), "rviz", "multi_lidar_calibration.rviz"]
    )

    return LaunchDescription(
        [
            _include("common", "veh_model.launch.py"),
            _include("lidar_preprocess", "static_tf_pub.launch.py"),
            _include("lidar_preprocess", "multi_lidar_preprocess.launch.py"),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz",
                output="screen",
                arguments=["-d", rviz_config],
            ),
        ]
    )
