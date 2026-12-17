from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("input_topic", default_value="/ins/raw"),
        DeclareLaunchArgument("window_size", default_value="10"),
        DeclareLaunchArgument("required_gnss_fix", default_value="6"),
        DeclareLaunchArgument("max_status_age_sec", default_value="1.0"),
        DeclareLaunchArgument("max_heading_std_deg", default_value="1.0"),
        DeclareLaunchArgument("gnss_horizontal_tolerance_m", default_value="0.35"),
        DeclareLaunchArgument("gnss_vertical_tolerance_m", default_value="0.5"),
        DeclareLaunchArgument("max_gnss_horizontal_std_m", default_value="0.5"),
        DeclareLaunchArgument("gnss_confirmation_samples", default_value="3"),
        DeclareLaunchArgument("enable_gnss_gap_recovery", default_value="true"),
        DeclareLaunchArgument("pitch_offset", default_value="0.0"),
        DeclareLaunchArgument("ins_to_veh_x", default_value="-0.1273"),
        DeclareLaunchArgument("ins_to_veh_y", default_value="0.0"),
        DeclareLaunchArgument("ins_to_veh_z", default_value="0.2511666667"),
        Node(
            package="deta100_process",
            executable="deta100_process",
            name="deta100_process",
            output="screen",
            parameters=[{
                "input_topic": LaunchConfiguration("input_topic"),
                "window_size": ParameterValue(LaunchConfiguration("window_size"), value_type=int),
                "required_gnss_fix": ParameterValue(LaunchConfiguration("required_gnss_fix"), value_type=int),
                "max_status_age_sec": ParameterValue(LaunchConfiguration("max_status_age_sec"), value_type=float),
                "max_heading_std_deg": ParameterValue(
                    LaunchConfiguration("max_heading_std_deg"), value_type=float),
                "gnss_horizontal_tolerance_m": ParameterValue(
                    LaunchConfiguration("gnss_horizontal_tolerance_m"), value_type=float),
                "gnss_vertical_tolerance_m": ParameterValue(
                    LaunchConfiguration("gnss_vertical_tolerance_m"), value_type=float),
                "max_gnss_horizontal_std_m": ParameterValue(
                    LaunchConfiguration("max_gnss_horizontal_std_m"), value_type=float),
                "gnss_confirmation_samples": ParameterValue(
                    LaunchConfiguration("gnss_confirmation_samples"), value_type=int),
                "enable_gnss_gap_recovery": ParameterValue(
                    LaunchConfiguration("enable_gnss_gap_recovery"), value_type=bool),
                "pitch_offset": ParameterValue(LaunchConfiguration("pitch_offset"), value_type=float),
                "ins_to_veh_x": ParameterValue(LaunchConfiguration("ins_to_veh_x"), value_type=float),
                "ins_to_veh_y": ParameterValue(LaunchConfiguration("ins_to_veh_y"), value_type=float),
                "ins_to_veh_z": ParameterValue(LaunchConfiguration("ins_to_veh_z"), value_type=float),
            }],
        ),
    ])
