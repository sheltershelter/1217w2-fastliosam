#!/usr/bin/env python3
"""Expand the installed launch, intercepting every process before execution."""
import json
from pathlib import Path
from unittest.mock import patch

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parent.parent
MAP = WORKSPACE / 'src/map/2026-11-17_14-32-40/2026-11-17_14-35-35.pcd'


def main():
    captured = {}

    def inspect(node, context):
        node._perform_substitutions(context)
        params = {}
        for value, is_file in node._Node__expanded_parameter_arguments or []:
            if is_file:
                for entry in (yaml.safe_load(Path(value).read_text()) or {}).values():
                    params.update(entry.get('ros__parameters', {}))
        captured[node.node_name] = params
        return None

    launch = Path(get_package_share_directory('running')) / 'launch/auto_drive.launch.py'
    service = LaunchService()
    service.include_launch_description(LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch)), launch_arguments={
            'map_file': str(MAP),
            'use_gnss': 'false',
            'navigation_params_file': str(WORKSPACE / 'src/common/config/scout_mini_navigation_trial.yaml'),
            'start_chassis': 'true',
        }.items())
    ]))
    with patch.object(Node, 'execute', inspect), patch.object(ExecuteProcess, 'execute', lambda *_: None):
        assert service.run() == 0
    ndt = next(params for name, params in captured.items() if name.endswith('ndt_localizer_core'))
    assert ndt['use_gnss'] is False, ndt
    assert ndt['initial_heading_target_file'] == '', ndt
    assert ndt['map_file'] == str(MAP), ndt
    assert any(name.endswith('scout_mini_base') for name in captured), captured.keys()
    (ROOT / 'manual_launch_parameters.json').write_text(json.dumps(captured, indent=2) + '\n')
    print(json.dumps({'processes_started': 0, 'ndt_parameters': ndt}, indent=2))


if __name__ == '__main__':
    main()
