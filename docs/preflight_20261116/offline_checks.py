#!/usr/bin/env python3
"""Run installed algorithm nodes with synthetic inputs, never chassis/sensor drivers.

All topics (including TF and command outputs) are remapped under a private
prefix; DDS is restricted to localhost in domain 173. Findings are written to
results.json. This script deliberately reports existing safety gaps as failures.
"""
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import json
from collections import deque

os.environ['ROS_DOMAIN_ID'] = '173'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rcl_interfaces.srv import SetParametersAtomically
from rcl_interfaces.msg import Parameter, ParameterValue
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import Path as RosPath, OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, Bool, String
from tf2_ros import TransformBroadcaster
from tf2_msgs.msg import TFMessage
import yaml

ROOT = Path('/home/shelter/ros2_ws')
OUT = Path(__file__).resolve().parent
PREFIX = '/preflight_20261116'


class Rig:
    def __init__(self):
        rclpy.init(args=['--ros-args', '-r', f'/tf:={PREFIX}/tf',
                         '-r', f'/tf_static:={PREFIX}/tf_static'])
        self.node = rclpy.create_node('offline_preflight')
        self.tf = TransformBroadcaster(self.node)
        self.processes, self.handles, self.pubs, self.messages = [], [], {}, {}
        self.results = []
        self.position = 0.0
        self.goal_stamp = None
        self.flags = dict(odom=True, tf=True, localization=True, path=True)
        self.odom_age = 0.0
        self.config = yaml.safe_load(
            (ROOT/'src/common/config/scout_mini_navigation_trial.yaml').read_text())
        c = self.config
        c['/path_follow']['ros__parameters'].update({
            'OdomSubTopic': PREFIX+'/tracking/odom',
            'PathSubTopic': PREFIX+'/tracking/path',
            'DesPointSubTopic': PREFIX+'/tracking/goal',
            'CmdPubTopic': PREFIX+'/tracking/cmd',
            'BrakePubTopic': PREFIX+'/tracking/brake',
            'LocalizationSubTopic': PREFIX+'/tracking/pose'})
        c['/local_planning']['ros__parameters'].update({
            'global_planning_path_topic': PREFIX+'/local/global_path',
            'odom_topic': PREFIX+'/local/odom', 'local_map_topic': PREFIX+'/local/map'})
        c['/global_planning']['ros__parameters'].update({
            'input_map_topic': PREFIX+'/global/map',
            'input_goal_topic': PREFIX+'/global/goal',
            'output_path_topic': PREFIX+'/global/path',
            'output_processed_map_topic': PREFIX+'/global/processed_map',
            'output_auxiliary_info_topic': PREFIX+'/global/auxiliary', 'info_flag': False})
        c['/grid_cost_map']['ros__parameters'].update({
            'global_laser_cloud_topic': PREFIX+'/cloud/global',
            'local_laser_cloud_topic': PREFIX+'/cloud/local'})
        c['/ndt_localizer_core'] = {'ros__parameters': {
            'use_gnss': False, 'rviz_pose_topic': PREFIX+'/ndt/init',
            'map_points_topic': PREFIX+'/ndt/map', 'current_points_topic': PREFIX+'/ndt/scan',
            'ndt_pose_topic': PREFIX+'/ndt/pose', 'resolution': 1.0,
            'max_iterations': 3, 'voxel_leaf_size': 0.2, 'map_voxel_leaf_size': 0.0,
            'converged_param_transform_probability': 1000000.0}}
        self.params = OUT/'isolated_params.yaml'
        self.params.write_text(yaml.safe_dump(c, sort_keys=False))
        for name, typ in [('tracking/cmd', Twist), ('tracking/brake', Bool),
                          ('tracking/state', String), ('local/path', RosPath),
                          ('global/path', RosPath), ('terrain/local', OccupancyGrid),
                          ('terrain/global', OccupancyGrid), ('ndt/pose', PoseStamped),
                          ('ndt/tf', TFMessage)]:
            self.messages[name] = deque(maxlen=150)
            self.node.create_subscription(typ, PREFIX+'/'+name,
                lambda msg, key=name: self.messages[key].append((time.monotonic(), msg)),
                self.qos(name in ('tracking/state', 'global/path', 'terrain/global')))

    @staticmethod
    def qos(latched=False):
        return QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)

    def publish(self, name, msg, latched=False):
        if name not in self.pubs:
            self.pubs[name] = self.node.create_publisher(type(msg), PREFIX+'/'+name, self.qos(latched))
        self.pubs[name].publish(msg)

    def launch(self, package, executable, remaps=(), extra_params=(), tf_prefix=PREFIX):
        allowed = {('tracking', 'main_path_follow'), ('local_planning', 'local_planning'),
                   ('global_planning', 'global_planning'), ('grid_cost_map', 'build_cost_map'),
                   ('ndt_localizer', 'ndt_localizer_core')}
        assert (package, executable) in allowed
        command = [str(ROOT/'install'/package/'lib'/package/executable), '--ros-args']
        for params in extra_params:
            command += ['--params-file', str(params)]
        command += ['--params-file', str(self.params)]
        assert tf_prefix.startswith(PREFIX)
        command += ['-r', f'/tf:={tf_prefix}/tf', '-r', f'/tf_static:={tf_prefix}/tf_static']
        for source, target in remaps:
            assert target.startswith(PREFIX+'/')
            command += ['-r', source+':='+target]
        handle = (OUT/(package+'.log')).open('w')
        self.handles.append(handle)
        self.processes.append(subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT))

    def stamp(self):
        return self.node.get_clock().now().to_msg()

    def path(self, stamp=None, end=8.0):
        path = RosPath(header=Header(stamp=stamp or self.goal_stamp or self.stamp(), frame_id='map'))
        for index in range(int(end/0.2)+1):
            pose = PoseStamped()
            pose.pose.position.x = index*0.2
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        return path

    def grid(self, value=0, frame='veh'):
        grid = OccupancyGrid(header=Header(stamp=self.stamp(), frame_id=frame))
        grid.info.width = grid.info.height = 100
        grid.info.resolution = 0.2
        grid.info.origin.position.x = grid.info.origin.position.y = -10.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [value]*10000
        return grid

    def feed(self):
        stamp = self.stamp()
        if self.flags['tf']:
            tf = TransformStamped(header=Header(stamp=stamp, frame_id='map'), child_frame_id='veh')
            tf.transform.translation.x = self.position
            tf.transform.rotation.w = 1.0
            self.tf.sendTransform(tf)
        if self.flags['odom']:
            odom = Odometry(header=Header(stamp=stamp, frame_id='odom'), child_frame_id='veh')
            if self.odom_age:
                odom.header.stamp = rclpy.time.Time(
                    nanoseconds=self.node.get_clock().now().nanoseconds-int(self.odom_age*1e9)).to_msg()
            self.publish('tracking/odom', odom)
        if self.flags['localization']:
            pose = PoseStamped(header=Header(stamp=stamp, frame_id='map'))
            pose.pose.position.x = self.position
            pose.pose.orientation.w = 1.0
            self.publish('tracking/pose', pose)
        if self.flags['path'] and self.goal_stamp:
            self.publish('tracking/path', self.path())

    def pump(self, seconds, extra=None):
        end, tick = time.monotonic()+seconds, 0.0
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= tick:
                self.feed()
                if extra:
                    extra()
                tick = now+0.05
            rclpy.spin_once(self.node, timeout_sec=0.01)
            for process in self.processes:
                if process.poll() is not None:
                    raise RuntimeError(f'algorithm process exited {process.returncode}; inspect logs')

    def last(self, name):
        return self.messages[name][-1][1] if self.messages[name] else None

    def record(self, name, passed, detail='', blocking=False):
        item = dict(name=name, passed=bool(passed), detail=detail, blocking=blocking)
        self.results.append(item)
        print(json.dumps(item, ensure_ascii=False), flush=True)

    def command_stopped(self):
        cmd, brake = self.last('tracking/cmd'), self.last('tracking/brake')
        return cmd is not None and brake is not None and cmd.linear.x == 0 and cmd.angular.z == 0 and brake.data

    def goal(self, end=8.0):
        self.goal_stamp = self.stamp()
        goal = PoseStamped(header=Header(stamp=self.goal_stamp, frame_id='map'))
        goal.pose.position.x, goal.pose.orientation.w = end, 1.0
        self.publish('tracking/goal', goal)

    def parameter(self, name, value):
        client = self.node.create_client(SetParametersAtomically, '/path_follow/set_parameters_atomically')
        assert client.wait_for_service(timeout_sec=2)
        request = SetParametersAtomically.Request(parameters=[Parameter(name=name, value=value)])
        future = client.call_async(request)
        end = time.monotonic()+2
        while not future.done() and time.monotonic() < end:
            self.pump(0.03)
        assert future.done()
        result = future.result().result
        self.node.destroy_client(client)
        return result

    def cloud(self, points, frame):
        fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
        return point_cloud2.create_cloud(Header(stamp=self.stamp(), frame_id=frame), fields, points)

    def close(self):
        for process in self.processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        for process in self.processes:
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.terminate()
                process.wait(timeout=3)
        for handle in self.handles:
            handle.close()
        self.node.destroy_node()
        rclpy.shutdown()
        (OUT/'results.json').write_text(json.dumps(self.results, ensure_ascii=False, indent=2)+'\n')


def main():
    rig = Rig()
    try:
        rig.launch('tracking', 'main_path_follow', [('/tracking/state', PREFIX+'/tracking/state')])
        rig.pump(1.5)
        rig.record('controller_waits_without_goal', rig.command_stopped() and
                   rig.last('tracking/state').data.startswith('WAITING'))
        rig.goal()
        rig.pump(1.1)
        cmd = rig.last('tracking/cmd')
        rig.record('controller_tracks_fresh_straight_path', cmd is not None and cmd.linear.x > 0 and
                   rig.last('tracking/state').data.startswith('TRACKING'), str(cmd))
        commands = [msg for _, msg in rig.messages['tracking/cmd']]
        rig.record('trial_command_limits', all(0 <= msg.linear.x <= 0.200001 and
                   abs(msg.angular.z) <= 0.300001 for msg in commands))
        rig.flags['odom'] = False
        rig.pump(0.8)
        rig.record('odometry_loss_stops', rig.command_stopped(), rig.last('tracking/state').data)
        rig.flags['odom'] = True
        rig.pump(0.4)
        rig.record('blocked_auto_resumes_with_fresh_inputs', rig.last('tracking/cmd').linear.x > 0,
                   'Observed existing behavior: operator must hold an independent stop during recovery.')
        rig.flags['localization'] = False
        rig.pump(1.2)
        rig.record('localization_loss_stops', rig.command_stopped(), rig.last('tracking/state').data)
        rig.flags['localization'] = True
        rig.pump(0.3)
        rig.flags['path'] = False
        rig.pump(1.25)
        rig.record('path_update_loss_stops', rig.command_stopped(), rig.last('tracking/state').data)
        rig.flags['path'] = True
        rig.pump(0.3)
        rig.flags['path'] = False
        empty = RosPath(header=Header(stamp=rig.goal_stamp, frame_id='map'))
        rig.publish('tracking/path', empty)
        rig.pump(0.2)
        rig.record('empty_current_task_path_stops', rig.command_stopped(), rig.last('tracking/state').data)
        rig.flags['path'] = True
        rig.pump(0.3)
        rig.odom_age = 0.8
        rig.pump(0.2)
        rig.record('repeated_stale_timestamp_stops', rig.command_stopped())
        rig.odom_age = -0.3
        rig.pump(0.2)
        rig.record('future_timestamp_stops', rig.command_stopped())
        rig.odom_age = 0.0
        rig.position = 7.2
        rig.pump(0.3)
        rig.record('goal_region_reaches', rig.command_stopped() and
                   rig.last('tracking/state').data.startswith('REACHED'))
        rig.position = 0.0
        rig.pump(0.3)
        rig.record('reached_latch_ignores_old_path', rig.command_stopped() and
                   rig.last('tracking/state').data.startswith('REACHED'))
        old_stamp = rig.goal_stamp
        rig.flags['path'] = False
        rig.goal(end=9.0)
        rig.pump(0.15, lambda: rig.publish('tracking/path', rig.path(stamp=old_stamp)))
        rig.record('new_goal_rejects_old_task_path', rig.command_stopped())
        rig.flags['path'] = True
        rig.pump(0.4)
        rig.record('new_goal_can_restart', rig.last('tracking/cmd').linear.x > 0)
        result = rig.parameter('Q_Set', ParameterValue(type=8, double_array_value=[2.0, 2.0]))
        rig.record('invalid_Q_dimension_rejected', not result.successful, result.reason)
        result = rig.parameter('Angular_max', ParameterValue(type=3, double_value=0.1))
        rig.record('inconsistent_turn_limits_rejected', not result.successful, result.reason)
        result = rig.parameter('RATE', ParameterValue(type=3, double_value=30.0))
        rig.record('startup_only_RATE_rejected', not result.successful, result.reason)
        result = rig.parameter('R_Set', ParameterValue(type=8, double_array_value=[7.0, 5.0]))
        rig.pump(0.2)
        rig.record('valid_runtime_weights_apply', result.successful and rig.last('tracking/cmd').linear.x > 0)

        rig.launch('local_planning', 'local_planning', [
            ('/local_planning/pdt_path_in_map', PREFIX+'/local/path'),
            ('/pdt_path_in_veh', PREFIX+'/local/veh_path'),
            ('/local_path_in_veh', PREFIX+'/local/reference'),
            ('/offset_path_in_veh', PREFIX+'/local/offset'),
            ('/offset_path_clusters', PREFIX+'/local/clusters')])
        local_value = [0]
        def local_feed():
            rig.publish('local/map', rig.grid(local_value[0]))
            rig.publish('local/odom', Odometry(header=Header(stamp=rig.stamp(), frame_id='odom')))
        rig.publish('local/global_path', rig.path(), latched=True)
        rig.pump(2.0, local_feed)
        path = rig.last('local/path')
        rig.record('local_planner_generates_free_path', path is not None and len(path.poses) >= 2)
        local_value[0] = 100
        rig.pump(0.6, local_feed)
        rig.record('local_planner_blocks_occupied_map', len(rig.last('local/path').poses) == 0)
        local_value[0] = -1
        rig.pump(0.6, local_feed)
        rig.record('local_planner_blocks_unknown_map', len(rig.last('local/path').poses) == 0)

        rig.launch('global_planning', 'global_planning')
        rig.pump(0.8)
        rig.publish('global/map', rig.grid(0, 'map'), latched=True)
        rig.pump(0.5)
        goal = PoseStamped(header=Header(stamp=rig.stamp(), frame_id='map'))
        goal.pose.position.x, goal.pose.orientation.w = 5.0, 1.0
        rig.publish('global/goal', goal)
        rig.pump(2.0)
        path = rig.last('global/path')
        rig.record('TSHAstar_OSQP_free_map_path', path is not None and len(path.poses) >= 3,
                   f'points={len(path.poses) if path else None}')
        goal.header.stamp, goal.pose.position.x = rig.stamp(), 100.0
        rig.publish('global/goal', goal)
        rig.pump(0.5)
        path = rig.last('global/path')
        rig.record('unreachable_goal_clears_global_path', path is not None and not path.poses)

        rig.launch('grid_cost_map', 'build_cost_map', [
            ('/grid_cost_map/local_occupancy_grid_map', PREFIX+'/terrain/local'),
            ('/grid_cost_map/global_occupancy_grid_map', PREFIX+'/terrain/global'),
            ('/grid_cost_map/local_grid_map', PREFIX+'/terrain/local_layers'),
            ('/grid_cost_map/global_grid_map', PREFIX+'/terrain/global_layers')],
            [ROOT/'install/grid_cost_map/share/grid_cost_map/config/legacy_terrain_filters.yaml'])
        ground = [(i*0.15, j*0.15, -0.1225, 1.0) for i in range(-40, 41) for j in range(-40, 41)]
        rig.publish('cloud/global', rig.cloud(ground, 'map'), latched=True)
        rig.pump(2.0)
        rig.pump(0.8, lambda: rig.publish('cloud/local', rig.cloud(ground, 'veh')))
        grid = rig.last('terrain/local')
        rig.record('terrain_filters_load_and_publish', grid is not None and grid.info.width > 0)
        rig.publish('cloud/local', rig.cloud([], 'veh'))
        rig.pump(0.4)
        grid = rig.last('terrain/local')
        all_free = grid is not None and bool(grid.data) and all(v == 0 for v in grid.data)
        rig.record('empty_cloud_must_not_be_free_map', not all_free,
                   f'width={grid.info.width if grid else None}; free={sum(v == 0 for v in grid.data) if grid else None}',
                   blocking=True)
        rig.publish('cloud/local', rig.cloud([(2.0, 0.0, -0.1225, 1.0)], 'veh'))
        rig.pump(0.4)
        grid = rig.last('terrain/local')
        rig.record('unobserved_cells_remain_unknown', grid is not None and any(v < 0 for v in grid.data),
                   f'unknown={sum(v < 0 for v in grid.data) if grid else None}', blocking=True)
        obstacle = [(i*0.15, j*0.15, 0.0775, 1.0) for i in range(10, 19) for j in range(-4, 5)]
        rig.publish('cloud/local', rig.cloud(ground+obstacle, 'veh'))
        rig.pump(0.4)
        grid = rig.last('terrain/local')
        rig.record('twenty_cm_obstacle_is_blocking', grid is not None and any(v > 50 for v in grid.data),
                   f'max_cost={max(grid.data) if grid and grid.data else None}', blocking=True)

        rig.launch('ndt_localizer', 'ndt_localizer_core', tf_prefix=PREFIX+'/ndt')
        identity = TransformStamped(header=Header(stamp=rig.stamp(), frame_id='map'), child_frame_id='odom')
        identity.transform.rotation.w = 1.0
        rig.publish('ndt/tf_static', TFMessage(transforms=[identity]), latched=True)
        target = [(i*0.2, j*0.2, k*0.2, 1.0) for i in range(-15, 16)
                  for j in range(-15, 16) for k in range(-5, 6)]
        rig.publish('ndt/map', rig.cloud(target, 'map'), latched=True)
        rig.pump(1.0)
        initial = PoseWithCovarianceStamped(header=Header(stamp=rig.stamp(), frame_id='map'))
        initial.pose.pose.orientation.w = 1.0
        rig.pump(0.4, lambda: rig.publish('ndt/init', initial))
        rig.pump(1.0, lambda: rig.publish('ndt/scan', rig.cloud(target, 'veh')))
        transforms = [tf for _, msg in rig.messages['ndt/tf'] for tf in msg.transforms
                      if tf.child_frame_id == 'veh']
        rejected = not rig.messages['ndt/pose']
        rig.record('NDT_quality_gate_rejects_pose', rejected)
        rig.record('NDT_rejected_pose_must_not_update_TF', rejected and not transforms,
                   f'accepted_poses={len(rig.messages["ndt/pose"])}; vehicle_transforms={len(transforms)}',
                   blocking=True)
    except Exception as error:
        rig.record('harness_completed', False, repr(error))
        raise
    finally:
        rig.close()
    if any(not result['passed'] for result in rig.results):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
