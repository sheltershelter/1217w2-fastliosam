"""Record a navigation trial and its configured inputs; starts no vehicle nodes."""

from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import yaml
from zoneinfo import ZoneInfo

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


CORE_TOPICS = [
    '/tf', '/tf_static', '/rosout', '/parameter_events',
    '/gnss', '/gnss_origin', '/ins/imu', '/imu/raw_data', '/odom_by_imu_gnss', '/ins/heading_invalid',
    '/global_laser_cloud_map', '/ndt_out/ndt_pose', '/ndt_out/ins_pose_guess_marker',
    '/grid_cost_map/global_occupancy_grid_map',
    '/grid_cost_map/local_occupancy_grid_map',
    '/grid_cost_map/global_grid_map', '/grid_cost_map/local_grid_map',
    '/processed_map', '/auxiliary_info', '/initialpose', '/move_base_simple/goal',
    '/global_planning/path', '/local_planning/pdt_path_in_map',
    '/local_path_in_veh', '/pdt_path_in_veh', '/offset_path_in_veh',
    '/offset_path_clusters', '/cmd_vel', '/brake', '/tracking/state',
    '/chassis/state', '/chassis/measured_twist',
    '/local_planning/input_timing', '/tracking/input_timing', '/tracking/metrics',
    '/local_planning/navigation_fallback',
]
SENSOR_TOPICS = ['/ins/raw', '/rslidar_points_fairy', '/all_lidars_preprocessed_ros']


def _record(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    bag_dir = Path(argument('bag_dir')).expanduser().resolve()
    snapshot_dir = bag_dir.with_name(bag_dir.name + '_context')
    for output in (bag_dir, snapshot_dir):
        if output.exists():
            raise ValueError(f'Output already exists; select a new bag_dir: {output}')
    params_file = Path(argument('navigation_params_file')).expanduser().resolve()
    if not params_file.is_file():
        raise ValueError(f'Navigation parameter file does not exist: {params_file}')
    sensor_value = argument('record_sensors').lower()
    if sensor_value not in ('true', 'false'):
        raise ValueError('record_sensors must be true or false')
    topics = CORE_TOPICS + (SENSOR_TOPICS if sensor_value == 'true' else [])
    config = yaml.safe_load(params_file.read_text()) or {}
    planner = config.get('/local_planning', config.get('local_planning', {}))
    if planner.get('ros__parameters', {}).get('enable_slow_curve_retry', False):
        topics.append('/local_planning/curve_profiled_path')
    map_value = argument('map_file')
    map_file = Path(map_value).expanduser().resolve() if map_value else None
    if map_file is not None and not map_file.is_file():
        raise ValueError(f'Map does not exist: {map_file}')
    qos_file = Path(get_package_share_directory('running')) / 'config/navigation_record_qos.yaml'

    # Keep the rosbag output directory absent: rosbag2 creates it itself.
    bag_dir.parent.mkdir(parents=True, exist_ok=True)
    snapshot_dir.mkdir()
    copies = [(params_file, snapshot_dir / 'navigation_params.yaml'),
              (qos_file, snapshot_dir / 'recorder_qos.yaml')]
    if map_file is not None:
        map_snapshot = snapshot_dir / 'map'
        map_snapshot.mkdir()
        copies.append((map_file, map_snapshot / map_file.name))
        for name in ('config.yaml', 'heading_target.txt'):
            path = map_file.parent / name
            if path.is_file():
                copies.append((path, map_snapshot / name))
    files = []
    for source, destination in copies:
        shutil.copy2(source, destination)
        files.append({'source': str(source), 'snapshot': str(destination),
                      'sha256': hashlib.sha256(destination.read_bytes()).hexdigest()})
    cmd = [
        'ros2', 'bag', 'record', '-s', 'sqlite3', '-o', str(bag_dir),
        '-d', '300', '-b', '1073741824', '--max-cache-size', '67108864',
        '--qos-profile-overrides-path', str(snapshot_dir / 'recorder_qos.yaml'),
        *topics,
    ]
    manifest = {
        'prepared_at': datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),
        'bag_dir': str(bag_dir), 'record_sensors': sensor_value == 'true',
        'topics': topics, 'files': files, 'command': cmd,
        'parameter_snapshot': 'Configured YAML only; dump live node parameters separately if tuned at runtime.',
        'ros_environment': {name: os.environ.get(name) for name in [
            'ROS_DISTRO', 'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION',
            'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
            'RMW_FASTRTPS_USE_QOS_FROM_XML', 'CYCLONEDDS_URI',
        ]},
    }
    (snapshot_dir / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(f'Navigation bag: {bag_dir}\nConfiguration/map snapshot: {snapshot_dir}', flush=True)
    return [ExecuteProcess(cmd=cmd, output='screen')]


def generate_launch_description():
    stamp = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S_%f')
    return LaunchDescription([
        DeclareLaunchArgument('bag_dir', default_value=str(
            Path.home() / 'ros2_ws/bags' / f'navigation_{stamp}')),
        DeclareLaunchArgument('navigation_params_file', default_value=str(
            Path(get_package_share_directory('common')) / 'config/scout_mini_navigation_trial.yaml')),
        DeclareLaunchArgument('map_file', default_value='',
                              description='Optional current PCD; also snapshot its GNSS configuration.'),
        DeclareLaunchArgument('record_sensors', default_value='true',
                              description='Include raw LiDAR/INS and preprocessed clouds; false reduces disk load.'),
        OpaqueFunction(function=_record),
    ])
