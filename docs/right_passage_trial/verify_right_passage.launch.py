"""Review automatically detected passages with localization and planning only."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, filename, **arguments):
    source = Path(get_package_share_directory(package)) / 'launch' / filename
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(source)), launch_arguments=arguments.items()
    )


def setup_trial(context):
    folder = Path(__file__).resolve().parent
    workspace = folder.parents[1]
    pcd = Path(LaunchConfiguration('trial_map_file').perform(context)).expanduser().resolve()
    heading = pcd.with_name('heading_target.txt')
    config = str(workspace / 'src/common/config/scout_mini_navigation_trial.yaml')
    clearance_config = LaunchConfiguration('clearance_params_file')
    terrain_defaults = Path(get_package_share_directory('grid_cost_map')) / 'config/legacy_terrain_filters.yaml'
    rviz = Path(get_package_share_directory('common')) / 'rviz/control.rviz'
    return [
        SetEnvironmentVariable('ROS_DOMAIN_ID', '73'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        include(
            'running', 'localization.launch.py',
            map_file=str(pcd),
            initial_heading_target_file=str(heading) if heading.is_file() else '',
            show_localization_rviz='false',
        ),
        Node(
            package='grid_cost_map', executable='build_cost_map', name='grid_cost_map',
            parameters=[str(terrain_defaults), config, clearance_config],
            output='screen',
        ),
        Node(
            package='global_planning', executable='global_planning', name='global_planning',
            parameters=[config, clearance_config],
            output='screen',
        ),
        include('local_planning', 'local_planning.launch.py', params_file=config),
        Node(
            package='rviz2', executable='rviz2', name='rviz', arguments=['-d', str(rviz)],
            remappings=[('/grid_cost_map/global_occupancy_grid_map', '/processed_map')],
        ),
    ]


def generate_launch_description():
    folder = Path(__file__).resolve().parent
    default_map = folder.parents[1] / 'src/map/2026-11-19_143533_online/2026-11-19_14-35-33.pcd'
    return LaunchDescription([
        DeclareLaunchArgument(
            'trial_map_file', default_value=str(default_map),
            description='Original PCD with its localization metadata in the same directory.',
        ),
        DeclareLaunchArgument('clearance_params_file',
                              default_value=str(folder / 'automatic_clearance_overrides.yaml'),
                              description='Overlay selecting automatic clearance or reviewed bounds.'),
        OpaqueFunction(function=setup_trial),
    ])
