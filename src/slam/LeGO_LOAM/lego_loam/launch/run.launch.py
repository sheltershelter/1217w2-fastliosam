from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("point_cloud_topic", default_value="/rslidar_points_fairy"),
            DeclareLaunchArgument(
                "forSlamPointCloudTopic", default_value="/static_point_ros"
            ),
            DeclareLaunchArgument(
                "fallbackForSlamPointCloudTopic",
                default_value="/all_lidars_preprocessed_ros",
            ),
            DeclareLaunchArgument("imu_topic", default_value="/imu/raw_data"),
            DeclareLaunchArgument("max_delay", default_value="-1"),
            DeclareLaunchArgument("loopTimeThre", default_value="60.0"),
            DeclareLaunchArgument("isLoopMode2D", default_value="false"),
            DeclareLaunchArgument("pitchShakeThre1D", default_value="0.10"),
            DeclareLaunchArgument("pitchDataThre", default_value="2.50"),
            DeclareLaunchArgument("coeffP", default_value="0.990"),
            DeclareLaunchArgument("coeffR", default_value="0.990"),
            DeclareLaunchArgument("coeffZ", default_value="0.990"),
            DeclareLaunchArgument("global_map_leaf_size", default_value="0.2"),
            Node(
                package="lego_loam",
                executable="imageProjection",
                name="imageProjection",
                output="screen",
                parameters=[
                    {"point_cloud_topic": LaunchConfiguration("point_cloud_topic")}
                ],
            ),
            Node(
                package="lego_loam",
                executable="featureAssociation",
                name="featureAssociation",
                output="screen",
                parameters=[{"imu_topic": LaunchConfiguration("imu_topic")}],
            ),
            Node(
                package="lego_loam",
                executable="mapOptmization",
                name="mapOptmization",
                output="screen",
                parameters=[
                    {
                        "imu_topic": LaunchConfiguration("imu_topic"),
                        "forSlamPointCloudTopic": LaunchConfiguration(
                            "forSlamPointCloudTopic"
                        ),
                        "fallbackForSlamPointCloudTopic": ParameterValue(
                            LaunchConfiguration("fallbackForSlamPointCloudTopic"),
                            value_type=str,
                        ),
                        "max_delay": ParameterValue(
                            LaunchConfiguration("max_delay"), value_type=int
                        ),
                        "loopTimeThre": ParameterValue(
                            LaunchConfiguration("loopTimeThre"), value_type=float
                        ),
                        "isLoopMode2D": ParameterValue(
                            LaunchConfiguration("isLoopMode2D"), value_type=bool
                        ),
                        "pitchShakeThre1D": ParameterValue(
                            LaunchConfiguration("pitchShakeThre1D"), value_type=float
                        ),
                        "pitchDataThre": ParameterValue(
                            LaunchConfiguration("pitchDataThre"), value_type=float
                        ),
                        "coeffP": ParameterValue(
                            LaunchConfiguration("coeffP"), value_type=float
                        ),
                        "coeffR": ParameterValue(
                            LaunchConfiguration("coeffR"), value_type=float
                        ),
                        "coeffZ": ParameterValue(
                            LaunchConfiguration("coeffZ"), value_type=float
                        ),
                        "global_map_leaf_size": ParameterValue(
                            LaunchConfiguration("global_map_leaf_size"), value_type=float
                        ),
                    }
                ],
            ),
            Node(
                package="lego_loam",
                executable="transformFusion",
                name="transformFusion",
                output="screen",
            ),
        ]
    )
