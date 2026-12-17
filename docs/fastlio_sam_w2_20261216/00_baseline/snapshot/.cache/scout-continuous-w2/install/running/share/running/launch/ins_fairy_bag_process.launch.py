"""Replay the ins_fairy bag through deta100_process."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    process_launch = PathJoinSubstitution(
        [FindPackageShare("deta100_process"), "launch", "deta100_process.launch.py"]
    )
    bag_player = ExecuteProcess(
        cmd=["ros2", "bag", "play", LaunchConfiguration("bag_path")],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "bag_path", default_value="/home/jiefan/Downloads/ins_fairy_005"
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(process_launch)
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=bag_player,
                    on_exit=[Shutdown(reason="ROS 2 bag playback finished")],
                )
            ),
            TimerAction(
                period=2.0,
                actions=[bag_player],
            ),
        ]
    )
