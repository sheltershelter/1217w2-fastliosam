"""Add planning/control to an already-running localization sensor chain.

No sensor, localization, TF, RViz or chassis processes are started here.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    actions = [DeclareLaunchArgument(
        'navigation_params_file',
        description='Required navigation YAML; choose the low-speed trial file for field tests.')]
    for package, filename in (
            ('grid_cost_map', 'start.launch.py'),
            ('global_planning', 'global_planning.launch.py'),
            ('local_planning', 'local_planning.launch.py'),
            ('tracking', 'tracking.launch.py')):
        path = os.path.join(get_package_share_directory(package), 'launch', filename)
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            launch_arguments={
                'params_file': LaunchConfiguration('navigation_params_file')}.items()))
    return LaunchDescription(actions)
