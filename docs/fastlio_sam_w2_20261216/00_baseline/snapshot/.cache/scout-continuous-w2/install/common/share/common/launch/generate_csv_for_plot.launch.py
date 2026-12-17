from pathlib import Path
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _node(context):
    path = Path(LaunchConfiguration('params_file').perform(context))
    config = yaml.safe_load(path.read_text())
    section = config.get('/path_follow', config.get('path_follow')) if isinstance(config, dict) else None
    params = section.get('ros__parameters') if isinstance(section, dict) else None
    if not isinstance(params, dict) or any(not isinstance(params.get(key), str) or not params[key]
                                         for key in ('CmdPubTopic', 'OdomSubTopic')):
        raise ValueError(f'{path}: missing path_follow command/odometry topics')
    return [Node(package='common', executable='generate_csv_for_plot',
                 name='generate_csv_for_plot', output='screen', parameters=[{
                     'command_topic': params['CmdPubTopic'],
                     'odom_topic': params['OdomSubTopic'],
                     'output_dir': LaunchConfiguration('output_dir'),
                 }])]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution(
                [FindPackageShare('common'), 'config', 'scout_mini_navigation.yaml'])),
            DeclareLaunchArgument('output_dir', default_value='/tmp/scout_mini_csv'),
            OpaqueFunction(function=_node),
        ]
    )
