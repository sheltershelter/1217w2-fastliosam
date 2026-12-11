#!/usr/bin/env python3
"""Drive the recorded routes with B parameters and point-cloud returns from moving viewpoints."""
import argparse
from collections import deque
import gzip
import json
import math
import os
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree
import rclpy

WORKSPACE = Path(__file__).resolve().parents[3]
RESULTS = Path(__file__).resolve().parent
sys.path.insert(0, str(WORKSPACE / 'docs/front_obstacle_replay'))
from closed_replay import Terrain, Stepper, child, cloud, integrate, rectangle_clearance
from bag_data import NSEC, rotate

PCD = WORKSPACE / 'src/map/2026-11-26_134714_online/2026-11-26_13-47-14.pcd'
PARAMS = RESULTS.parent / 'configs/profile_b-2.0.yaml'
PLANT = ((1.007151597968059, .17204359354973467, .11),
         (.9733191453747151, .15422577993828643, .09))
DT = 0.05
PLAN_STEPS = 2
SENSOR_Z = .5525
GROUND_IN_VEH = -.1225
RANGE = 18.
AZIMUTH_BINS = 720
ELEVATION_STEP = 1.
DEFAULT_FILTER_CEILING = 1.0


def world_points():
    with PCD.open('rb') as stream:
        for line in stream:
            if line.startswith(b'DATA'):
                if line.strip() != b'DATA ascii':
                    raise ValueError('Expected an ASCII PCD')
                return np.loadtxt(stream, usecols=(0, 1, 2), dtype=np.float32)
    raise ValueError('Missing PCD data')


def map_return(pose, world, tree, sensor_ceiling):
    """Approximate visibility by selecting the nearest return per angular bin."""
    xy = pose[:2]
    nearest_distances, support = tree.query(xy, k=24)
    ground = float(np.quantile(world[support, 2], .20))
    local = world[tree.query_ball_point(xy, RANGE)].copy()
    local[:, :2] = (local[:, :2] - xy) @ rotate(-pose[2])
    local[:, 2] -= ground - GROUND_IN_VEH
    x = local[:, 0] + .003
    y = local[:, 1]
    dz = local[:, 2] - SENSOR_Z
    planar = np.hypot(x, y)
    azimuth = np.arctan2(y, x)
    elevation = np.degrees(np.arctan2(dz, planar))
    # Approximate vertical coverage and suppress the immediate sensor/vehicle footprint.
    keep = (planar >= .4) & (elevation >= -45) & (elevation < 45)
    indices = np.flatnonzero(keep)
    az_bin = ((azimuth[keep] + np.pi) * AZIMUTH_BINS / (2*np.pi)).astype(int) % AZIMUTH_BINS
    el_bin = ((elevation[keep] + 45) / ELEVATION_STEP).astype(int)
    angular_bin = el_bin * AZIMUTH_BINS + az_bin
    distance = np.hypot(planar[keep], dz[keep])
    by_range = np.argsort(distance, kind='stable')
    _, first = np.unique(angular_bin[by_range], return_index=True)
    raw = local[indices[by_range[first]]]
    processed = raw[(raw[:, 2] < sensor_ceiling) & (raw[:, 2] > -.55)]
    return raw, processed, ground, float(nearest_distances[0])


class MapTerrain(Terrain):
    """Provide actual mapped points to the costmap gate; hold the recorded global route."""
    def __init__(self, world, output):
        super().__init__(PARAMS, output, front=True)
        self.world = world

    def __enter__(self):
        self.proc = self.process.__enter__()
        try:
            self.wait(lambda: self.global_pub.get_subscription_count() and self.scan_pub.get_subscription_count()
                      and self.raw_pub.get_subscription_count())
            self.global_pub.publish(cloud(self.world, 'map', 1))
            self.wait(lambda: self.global_grid is not None and self.global_grid.info.width > 0)
            return self
        except BaseException:
            self.process.__exit__(*sys.exc_info())
            self.node.destroy_node()
            raise


def input_data(scene, start_mode):
    source = RESULTS.parent / 'fit/profile_b-2.0' / f'{scene}-fixed.json.gz'
    with gzip.open(source, 'rt') as stream:
        reference = json.load(stream)
    geometry = reference['geometry']
    route = np.array(geometry['route'])
    if start_mode == 'recorded':
        pose = np.array(reference['trace'][0]['pose'])
    else:
        delta = route[3, :2] - route[0, :2]
        pose = np.array([*route[0, :2], math.atan2(delta[1], delta[0])])
    # The fixed bollard is scored using the XY footprint observed by the vehicle.
    # Do not add points to, or change, the simulated scan.
    scoring = RESULTS.parent / 'fit/profile_b-2.0/bollard_early-fixed.json.gz'
    with gzip.open(scoring, 'rt') as stream:
        bollard = np.array(json.load(stream)['geometry']['scoring_points'])
    return pose, route, geometry['goal'], bollard, str(source)


def drive(args, world, tree):
    start, route, goal, bollard, input_path = input_data(args.scene, args.start)
    original_route = route
    if args.reference:
        reference = json.loads(args.reference.read_text())
        route = np.array(reference['route'])
        if not (np.allclose(start, reference['start_pose']) and np.allclose(goal, reference['goal'])):
            raise ValueError('Replanned reference start or goal differs from selected mission')
    pose = start.copy()
    speed = np.zeros(2)
    max_speed = np.array([2.0, .80])
    command = deque([(float('-inf'), np.zeros(2))])
    trace = []
    settled_frames = 0
    last_moving_time = 0.
    trigger = 'time_limit'
    ns_origin = 1_796_000_000 * NSEC
    args.output.mkdir(parents=True, exist_ok=True)
    with MapTerrain(world, args.output) as terrain, child(
        str(args.build / 'replay_step'), '--ros-args', '--params-file', str(PARAMS),
        '-r', '/cmd_vel:=/offline/command', '-r', '/brake:=/offline/brake',
        log=args.output / 'tracker.log', pipe=True,
    ) as controller:
        stepper = Stepper(controller)
        stepper.route(ns_origin - 1, goal, route)
        for step in range(round(args.seconds / DT) + 1):
            t = round(step * DT, 9)
            plan = step % PLAN_STEPS == 0
            grid, costs, scan_info = None, None, None
            if plan:
                raw, processed, ground, nearest = map_return(pose, world, tree, args.sensor_ceiling)
                if not len(processed):
                    raise RuntimeError(f'No simulated returns at {t:.2f} s, pose {pose}')
                grid = terrain.get(processed, raw=raw)
                costs = np.array(grid.data, dtype=np.int8)
                scan_info = dict(raw_returns=len(raw), processed_returns=len(processed), ground_z_m=ground,
                                 nearest_xy_return_m=nearest, occupied_grid_cells=int(np.sum(costs>=99)))
            reply = stepper.step(ns_origin + round(t * NSEC), pose, *speed, grid, costs)
            diagnostics, output = reply['control'], reply['actuation']
            if not ((output['brake'] == diagnostics['brake']) and abs(output['v']-diagnostics['command_linear_mps'])<1e-7
                    and abs(output['w']-diagnostics['command_angular_radps'])<1e-7):
                raise RuntimeError(f'Actuation/diagnostics mismatch at {t:.2f}s')
            twist = np.array([output['v'], output['w']])
            scale = max(1., float(np.max(np.abs(twist) / max_speed)))
            command.append((t, np.zeros(2) if output['brake'] else twist / scale))
            next_speed = np.array([
                speed[i] * math.exp(-DT / tau) + gain * (1. - math.exp(-DT / tau)) *
                    next(value[i] for earlier, value in reversed(command) if earlier <= t + DT/2 - delay)
                for i,(gain,tau,delay) in enumerate(PLANT)
            ])
            while len(command)>1 and command[1][0] < t-1.0:
                command.popleft()
            gap = rectangle_clearance(bollard, pose)
            trace.append(dict(t_s=t, pose=pose.tolist(), model_twist=speed.tolist(), actuation=output,
                              control=diagnostics, scan=scan_info, path=reply.get('path'), bollard_gap_m=gap))
            if step % 200 == 0:
                print(f'{t:.1f}s pose {np.round(pose, 2)} remaining {math.dist(pose[:2],goal):.2f} m '
                      f'{diagnostics["state"]}: {diagnostics["stop_reason"]}', flush=True)
            if diagnostics['state']=='REACHED' and output['brake'] and np.max(np.abs(speed))<.03:
                settled_frames += 1
                if settled_frames>=6:
                    trigger = 'reached_and_settled'
                    break
            else:
                settled_frames = 0
            if np.max(np.abs(speed))>.04:
                last_moving_time = t
            if t-last_moving_time>=8.:
                trigger = 'stalled'
                break
            if gap < 0:
                trigger = 'bollard_footprint_overlap'
                break
            pose = integrate(pose, *(speed+next_speed)*.5, DT)
            speed = next_speed
    result = dict(scene=args.scene, start_mode=args.start, seed_pose=start.tolist(), original_reference=original_route.tolist(),
                  driven_reference=route.tolist(), alternate_reference=str(args.reference) if args.reference else None,
                  goal=goal, sensor_ceiling_m=args.sensor_ceiling, input_trace=input_path, pcd=str(PCD), params=str(PARAMS), status=trigger,
                  final_goal_distance_m=math.dist(trace[-1]['pose'][:2],goal), trace=trace)
    with gzip.open(args.output / 'trace.json.gz', 'wt') as stream:
        json.dump(result, stream, ensure_ascii=False, allow_nan=False, separators=(',', ':'))
    print(trigger, f'{t:.2f}s', f'{result["final_goal_distance_m"]:.2f}m from goal', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene', choices=('turn2', 'turn4'))
    parser.add_argument('--start', choices=('recorded','aligned'), default='recorded')
    parser.add_argument('--domain', type=int, required=True)
    parser.add_argument('--build', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=100.)
    parser.add_argument('--reference', type=Path)
    parser.add_argument('--sensor-ceiling', type=float, default=DEFAULT_FILTER_CEILING)
    args = parser.parse_args()
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=str(args.domain), RCUTILS_LOGGING_USE_STDOUT='0')
    points = world_points()
    tree = cKDTree(points[:, :2])
    rclpy.init(args=[])
    try:
        drive(args, points, tree)
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
