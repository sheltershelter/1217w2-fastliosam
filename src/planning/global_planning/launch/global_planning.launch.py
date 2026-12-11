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
    section = config.get('/global_planning', config.get('global_planning')) if isinstance(config, dict) else None
    if not isinstance(section, dict) or not isinstance(section.get('ros__parameters'), dict):
        raise ValueError(f'{params_file}: missing /global_planning.ros__parameters section')
    parameters = [str(params_file)]
    if IfCondition(LaunchConfiguration('global_clearance_auto')).evaluate(context):
        parameters.append({'input_terrain_map_topic': '/grid_cost_map/global_terrain_cost'})
    if (section['ros__parameters'].get('planner_name', 'TSHAstar') == 'TSHAstar' and
            IfCondition(LaunchConfiguration('global_obstacle_replan')).evaluate(context)):
        tracking = config.get('/path_follow', config.get('path_follow', {})).get('ros__parameters', {})
        parameters.append({
            'enable_global_obstacle_replan': True,
            'obstacle_replan_goal_stop_distance_m': float(tracking.get('d_stop', 1.0)),
        })
    return [Node(package='global_planning', executable='global_planning', name='global_planning',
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
