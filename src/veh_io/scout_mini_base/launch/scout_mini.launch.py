from pathlib import Path
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _node(context):
    params_file = Path(LaunchConfiguration('params_file').perform(context))
    config = yaml.safe_load(params_file.read_text())
    section = config.get('/scout_mini_base', config.get('scout_mini_base')) if isinstance(config, dict) else None
    if not isinstance(section, dict) or not isinstance(section.get('ros__parameters'), dict):
        raise ValueError(f'{params_file}: missing /scout_mini_base.ros__parameters section')
    overrides = {}
    interface = LaunchConfiguration('can_interface').perform(context)
    if interface:
        if section['ros__parameters'].get('transport', 'gcan_tcp') != 'socketcan':
            raise ValueError('can_interface applies only to transport=socketcan; CANNet uses tcp_host/tcp_port in YAML')
        overrides['can_interface'] = interface
    return [Node(package='scout_mini_base', executable='scout_mini_node',
                 name='scout_mini_base', output='screen',
                 parameters=[str(params_file), overrides])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution(
            [FindPackageShare('common'), 'config', 'scout_mini_navigation.yaml']),
            description='ROS parameter YAML; node values are taken from its matching section.'),
        DeclareLaunchArgument('can_interface', default_value='',
                              description='Optional explicit override; empty keeps the YAML value.'),
        OpaqueFunction(function=_node),
    ])
