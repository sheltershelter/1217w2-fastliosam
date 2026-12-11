from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("tcp_port", default_value="5001"),
            DeclareLaunchArgument(
                "map_topic", default_value="/grid_cost_map/global_occupancy_grid_map"
            ),
            DeclareLaunchArgument(
                "path_topic", default_value="/global_planning/path"
            ),
            DeclareLaunchArgument("gnss_topic", default_value="/gnss"),
            DeclareLaunchArgument(
                "goal_topic", default_value="/move_base_simple/goal"
            ),
            Node(
                package="remote",
                executable="remote",
                name="remote",
                output="screen",
                parameters=[
                    {
                        "tcp_port": ParameterValue(
                            LaunchConfiguration("tcp_port"), value_type=int
                        ),
                        "map_topic": LaunchConfiguration("map_topic"),
                        "path_topic": LaunchConfiguration("path_topic"),
                        "gnss_topic": LaunchConfiguration("gnss_topic"),
                        "goal_topic": LaunchConfiguration("goal_topic"),
                    }
                ],
            ),
        ]
    )
