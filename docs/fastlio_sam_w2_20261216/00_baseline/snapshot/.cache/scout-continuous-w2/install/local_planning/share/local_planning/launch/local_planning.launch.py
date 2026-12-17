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
    section = config.get('/local_planning', config.get('local_planning')) if isinstance(config, dict) else None
    if not isinstance(section, dict) or not isinstance(section.get('ros__parameters'), dict):
        raise ValueError(f'{params_file}: missing /local_planning.ros__parameters section')
    return [Node(package='local_planning', executable='local_planning', name='local_planning',
             output='screen', parameters=[str(params_file)])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution(
            [FindPackageShare('common'), 'config', 'scout_mini_navigation.yaml']),
            description='ROS parameter YAML; node values are taken from its matching section.'),
        OpaqueFunction(function=_node),
    ])
