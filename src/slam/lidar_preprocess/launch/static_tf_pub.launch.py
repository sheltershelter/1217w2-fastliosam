from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="map2vmap",
                output="screen",
                arguments=[
                    "--x", "0", "--y", "0", "--z", "0",
                    "--roll", "1.570795", "--pitch", "0", "--yaw", "1.570795",
                    "--frame-id", "map", "--child-frame-id", "vmap",
                ],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="odom2vodom",
                output="screen",
                arguments=[
                    "--x",
                    "0",
                    "--y",
                    "0",
                    "--z",
                    "0",
                    "--roll",
                    "1.570795",
                    "--pitch",
                    "0",
                    "--yaw",
                    "1.570795",
                    "--frame-id",
                    "odom",
                    "--child-frame-id",
                    "vodom",
                ],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="vmap2vlidar_init",
                output="screen",
                arguments=[
                    "--x",
                    "0",
                    "--y",
                    "0.5525",
                    "--z",
                    "-0.003",
                    "--roll",
                    "0",
                    "--pitch",
                    "0",
                    "--yaw",
                    "0",
                    "--frame-id",
                    "vmap",
                    "--child-frame-id",
                    "vlidar_init",
                ],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="vveh2veh",
                output="screen",
                arguments=[
                    "--x",
                    "0",
                    "--y",
                    "0",
                    "--z",
                    "0",
                    "--roll",
                    "-1.570795",
                    "--pitch",
                    "-1.570795",
                    "--yaw",
                    "0",
                    "--frame-id",
                    "vveh",
                    "--child-frame-id",
                    "veh",
                ],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="vveh2vrslidar_link",
                output="screen",
                arguments=[
                    "--x",
                    "0",
                    "--y",
                    "0.5525",
                    "--z",
                    "-0.003",
                    "--roll",
                    "0",
                    "--pitch",
                    "0",
                    "--yaw",
                    "0",
                    "--frame-id",
                    "vveh",
                    "--child-frame-id",
                    "vrslidar_link",
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("common"),
                            "launch",
                            "sensors_static_tf.launch.py",
                        ]
                    )
                )
            ),
        ]
    )
