from pathlib import Path
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _node(context):
    params_file = Path(LaunchConfiguration('params_file').perform(context))
    config = yaml.safe_load(params_file.read_text())
    section = config.get('/grid_cost_map', config.get('grid_cost_map')) if isinstance(config, dict) else None
    if not isinstance(section, dict) or not isinstance(section.get('ros__parameters'), dict):
        raise ValueError(f'{params_file}: missing /grid_cost_map.ros__parameters section')
    parameters = [
        PathJoinSubstitution([FindPackageShare('grid_cost_map'), 'config', 'legacy_terrain_filters.yaml']),
        str(params_file),
    ]
    if IfCondition(LaunchConfiguration('global_clearance_auto')).evaluate(context):
        parameters.append({'global_clearance_auto': True})
    planner = config.get('/global_planning', config.get('global_planning', {})).get('ros__parameters', {})
    if (planner.get('planner_name', 'TSHAstar') == 'TSHAstar' and
            IfCondition(LaunchConfiguration('global_obstacle_replan')).evaluate(context)):
        parameters.append({'enable_global_obstacle_replan': True})
    return [Node(package='grid_cost_map', executable='build_cost_map', name='grid_cost_map',
                 output='screen', parameters=parameters)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution(
            [FindPackageShare('common'), 'config', 'scout_mini_navigation.yaml']),
            description='ROS parameter YAML; node values are taken from its matching section.'),
        DeclareLaunchArgument('global_clearance_auto', default_value='false'),
        DeclareLaunchArgument('global_obstacle_replan', default_value='false'),
        OpaqueFunction(function=_node),
    ])
