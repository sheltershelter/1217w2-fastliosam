#!/usr/bin/env python3
"""Expand the installed SLAM launch without starting any node or process."""
import argparse
import json
from pathlib import Path
from unittest.mock import patch

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--expect-saver-topic', default='/laser_cloud_surround')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    captured = {}

    def inspect_node(node, context):
        node._perform_substitutions(context)
        params = {}
        for value, is_file in node._Node__expanded_parameter_arguments or []:
            if is_file:
                data = yaml.safe_load(Path(value).read_text()) or {}
                for entry in data.values():
                    params.update(entry.get('ros__parameters', {}))
        captured['/' + node.node_name.rsplit('/', 1)[-1]] = params
        return None

    source = Path(get_package_share_directory('running')) / 'launch/slam.launch.py'
    service = LaunchService()
    service.include_launch_description(LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(source)),
                                 launch_arguments={'map_dir': '/tmp/map_launch_check'}.items())
    ]))
    # Both action classes are intercepted: this check cannot start drivers/RViz.
    with patch.object(Node, 'execute', inspect_node), patch.object(
            ExecuteProcess, 'execute', lambda *_: None):
        assert service.run() == 0
    result = {name: captured[name] for name in ['/imageProjection', '/map_saver']}
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    assert result['/imageProjection']['point_cloud_topic'] == '/rslidar_points_fairy', result
    assert result['/map_saver']['point_cloud_topic'] == args.expect_saver_topic, result
    assert result['/map_saver']['map_dir'] == '/tmp/map_launch_check', result
    assert result['/map_saver']['wait_for_save_trigger'] is True, result
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
