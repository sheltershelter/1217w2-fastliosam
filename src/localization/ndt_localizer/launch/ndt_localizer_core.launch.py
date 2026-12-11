from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    rviz_pose_topic = LaunchConfiguration("rviz_pose_topic")
    map_points_topic = LaunchConfiguration("map_points_topic")
    current_points_topic = LaunchConfiguration("current_points_topic")
    use_gnss = LaunchConfiguration("use_gnss")
    gnss_topic = LaunchConfiguration("gnss_topic")
    map_file = LaunchConfiguration("map_file")
    initial_heading_target_file = LaunchConfiguration("initial_heading_target_file")
    ndt_pose_topic = LaunchConfiguration("ndt_pose_topic")
    trans_epsilon = LaunchConfiguration("trans_epsilon")
    step_size = LaunchConfiguration("step_size")
    resolution = LaunchConfiguration("resolution")
    max_iterations = LaunchConfiguration("max_iterations")
    converged_param_transform_probability = LaunchConfiguration(
        "converged_param_transform_probability")
    max_measurement_range = LaunchConfiguration("max_measurement_range")
    voxel_leaf_size = LaunchConfiguration("voxel_leaf_size")
    map_voxel_leaf_size = LaunchConfiguration("map_voxel_leaf_size")
    veh_frame = LaunchConfiguration("veh_frame")
    map_frame = LaunchConfiguration("map_frame")

    return LaunchDescription([
        DeclareLaunchArgument("rviz_pose_topic", default_value="/initialpose"),
        DeclareLaunchArgument("map_points_topic", default_value="/global_laser_cloud_map"),
        DeclareLaunchArgument("current_points_topic", default_value="/all_lidars_preprocessed_ros"),
        DeclareLaunchArgument("use_gnss", default_value="true"),
        DeclareLaunchArgument("gnss_topic", default_value="/gnss"),
        DeclareLaunchArgument("map_file", default_value=""),
        DeclareLaunchArgument("initial_heading_target_file", default_value="",
                              description="Optional TXT with one target GPS latitude, longitude pair."),
        DeclareLaunchArgument("ndt_pose_topic", default_value="/ndt_out/ndt_pose"),
        DeclareLaunchArgument(
            "ins_pose_guess_marker_topic", default_value="/ndt_out/ins_pose_guess_marker"
        ),
        DeclareLaunchArgument("trans_epsilon", default_value="0.005"),
        DeclareLaunchArgument("step_size", default_value="0.1"),
        DeclareLaunchArgument("resolution", default_value="2.0"),
        DeclareLaunchArgument("max_iterations", default_value="50"),
        DeclareLaunchArgument("converged_param_transform_probability", default_value="4.5"),
        DeclareLaunchArgument("max_measurement_range", default_value="120.0"),
        DeclareLaunchArgument("voxel_leaf_size", default_value="0.20"),
        DeclareLaunchArgument("map_voxel_leaf_size", default_value="0.0"),
        DeclareLaunchArgument("veh_frame", default_value="veh"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        Node(
            package="ndt_localizer",
            executable="ndt_localizer_core",
            name="ndt_localizer_core",
            output="screen",
            parameters=[{
                "rviz_pose_topic": rviz_pose_topic,
                "map_points_topic": map_points_topic,
                "current_points_topic": current_points_topic,
                "use_gnss": ParameterValue(use_gnss, value_type=bool),
                "gnss_topic": gnss_topic,
                "map_file": map_file,
                "initial_heading_target_file": initial_heading_target_file,
                "ndt_pose_topic": ndt_pose_topic,
                "ins_pose_guess_marker_topic": LaunchConfiguration("ins_pose_guess_marker_topic"),
                "trans_epsilon": ParameterValue(trans_epsilon, value_type=float),
                "step_size": ParameterValue(step_size, value_type=float),
                "resolution": ParameterValue(resolution, value_type=float),
                "max_iterations": ParameterValue(max_iterations, value_type=int),
                "converged_param_transform_probability":
                    ParameterValue(converged_param_transform_probability, value_type=float),
                "max_measurement_range": ParameterValue(max_measurement_range, value_type=float),
                "voxel_leaf_size": ParameterValue(voxel_leaf_size, value_type=float),
                "map_voxel_leaf_size": ParameterValue(
                    map_voxel_leaf_size, value_type=float),
                "veh_frame": veh_frame,
                "map_frame": map_frame,
            }],
        ),
    ])
