from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="veh2rslidar_link",
                output="screen",
                arguments=[
                    "--x",
                    "-0.003",
                    "--y",
                    "0",
                    "--z",
                    "0.5525",
                    "--roll",
                    "0",
                    "--pitch",
                    "0",
                    "--yaw",
                    "0",
                    "--frame-id",
                    "veh",
                    "--child-frame-id",
                    "rslidar_link",
                ],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="veh2imu_gnss",
                output="screen",
                arguments=[
                    "--x",
                    "-0.1273",
                    "--y",
                    "0",
                    "--z",
                    "0.2511666667",
                    "--roll",
                    "3.141592653589793",
                    "--pitch",
                    "0",
                    "--yaw",
                    "0",
                    "--frame-id",
                    "veh",
                    "--child-frame-id",
                    "imu_gnss",
                ],
            ),
            # Logical FLU frame shared by /ins/imu and /imu/raw_data.
            # Keep the existing imu_gnss FRD frame for raw-device consumers.
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="veh2imu_link",
                output="screen",
                arguments=[
                    "--x", "-0.1273", "--y", "0", "--z", "0.2511666667",
                    "--roll", "0", "--pitch", "0", "--yaw", "0",
                    "--frame-id", "veh", "--child-frame-id", "imu_link",
                ],
            ),
        ]
    )
