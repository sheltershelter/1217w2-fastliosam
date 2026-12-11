#!/usr/bin/env python3
"""Summarize tracking trials from one or more ROS 2 SQLite bags."""

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
import sqlite3

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


GOAL = '/move_base_simple/goal'
STATE = '/tracking/state'
METRICS = '/tracking/metrics'
CMD = '/cmd_vel'
POSE = '/ndt_out/ndt_pose'
FEEDBACK = '/chassis/measured_twist'
IMU = '/ins/imu'
IMU_COMPAT = '/imu/raw_data'
TOPICS = (GOAL, STATE, METRICS, CMD, POSE, FEEDBACK, IMU, IMU_COMPAT)
NANOSECONDS = 1_000_000_000
BEIJING = timezone(timedelta(hours=8))


def read_bag(bag):
    files = sorted(bag.glob('*.db3'))
    if not files:
        raise ValueError(f'No SQLite bag files in {bag}')
    rows = {topic: [] for topic in TOPICS}
    for file in files:
        with sqlite3.connect(file.resolve().as_uri() + '?mode=ro', uri=True) as db:
            types = {
                topic_id: (topic, get_message(type_name))
                for topic_id, topic, type_name in db.execute('SELECT id,name,type FROM topics')
                if topic in rows
            }
            if not types:
                continue
            placeholders = ','.join('?' for _ in types)
            query = f'SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN ({placeholders})'
            for topic_id, received, payload in db.execute(query, tuple(types)):
                topic, message_type = types[topic_id]
                msg = deserialize_message(payload, message_type)
                if topic == METRICS:
                    value = json.loads(msg.data)
                elif topic == STATE:
                    value = msg.data.partition(':')[0]
                elif topic in (GOAL, POSE):
                    stamp = msg.header.stamp.sec * NANOSECONDS + msg.header.stamp.nanosec
                    value = (stamp, msg.header.frame_id.lstrip('/'),
                             (msg.pose.position.x, msg.pose.position.y))
                elif topic in (IMU, IMU_COMPAT):
                    value = (msg.linear_acceleration.z, msg.angular_velocity.y, msg.header.frame_id)
                else:
                    twist = msg if topic == CMD else msg.twist
                    value = (twist.linear.x, twist.angular.z)
                rows[topic].append((received, value))
    for samples in rows.values():
        samples.sort(key=lambda row: row[0])
    return rows


def timestamp(ns):
    if ns is None:
        return None
    return datetime.fromtimestamp(ns / NANOSECONDS, BEIJING).isoformat(timespec='milliseconds')


def absolute_stats(values, scale=1):
    values = sorted(abs(v) * scale for v in values if v is not None and math.isfinite(v))
    if not values:
        return None
    rank = (len(values) - 1) * 0.95
    lo, hi = math.floor(rank), math.ceil(rank)
    p95 = values[lo] + (values[hi] - values[lo]) * (rank - lo)
    return {'samples': len(values), 'p95': round(p95, 6), 'max': round(values[-1], 6)}


def stopped_position(reached, end, feedback, pose_rows, pose_times, frame, goal_xy):
    """Take the pose after 0.3 s of continuous near-zero measured chassis motion."""
    first_still = None
    previous = None
    for t, (v, w) in feedback:
        if t < reached:
            continue
        if t >= end or t - reached > 5 * NANOSECONDS:
            break
        if not (abs(v) <= 0.03 and abs(w) <= 0.05):
            first_still = None
            previous = None
            continue
        if previous is None or t - previous > 250_000_000:
            first_still = t
        previous = t
        if t - first_still < 300_000_000:
            continue
        index = bisect_right(pose_times, t) - 1
        if index >= 0:
            stamp, pose_frame, xy = pose_rows[index][1]
            if stamp > 0 and 0 <= t - stamp <= 500_000_000 and pose_frame == frame:
                return {'time': timestamp(t), 'xy_m': xy,
                        'distance_to_goal_m': round(math.dist(xy, goal_xy), 6)}
    return None


def summarize(bag, bend_threshold, rate):
    rows = read_bag(bag)
    times = {topic: [t for t, _ in samples] for topic, samples in rows.items()}
    goals = rows[GOAL]
    if not goals:
        raise ValueError(f'No navigation goals recorded in {bag}')
    bag_end = max(t[-1] for t in times.values() if t) + 1

    def between(topic, start, end):
        return rows[topic][bisect_left(times[topic], start):bisect_left(times[topic], end)]

    missions = []
    for i, (sent, (goal_stamp, frame, goal_xy)) in enumerate(goals):
        end = goals[i + 1][0] if i + 1 < len(goals) else bag_end
        states = between(STATE, sent, end)
        started = next((t for t, state in states if t >= sent and state == 'TRACKING'), None)
        reached = next((t for t, state in states if started is not None and t >= started
                        and state == 'REACHED'), None)
        result = {'goal': i + 1, 'goal_xy_m': goal_xy, 'goal_frame': frame,
                  'tracking_started': timestamp(started), 'reached': timestamp(reached)}
        if started is None:
            missions.append(result)
            continue
        active_end = reached if reached is not None else end
        result['tracking_window_sec'] = round((active_end - started) / NANOSECONDS, 6)
        imu_topic = IMU if between(IMU, started, active_end) else IMU_COMPAT
        imu = [sample for _, sample in between(imu_topic, started, active_end)
               if math.isfinite(sample[0]) and math.isfinite(sample[1])]
        if imu:
            count = len(imu)
            mean_z = math.fsum(z for z, _, _ in imu) / count
            result['imu_tracking'] = {
                'topic': imu_topic,
                'frames': sorted({frame for _, _, frame in imu}),
                'samples': count,
                'vertical_accel_rms_mps2': math.sqrt(math.fsum(z * z for z, _, _ in imu) / count),
                'vertical_accel_demeaned_rms_mps2': math.sqrt(
                    math.fsum((z - mean_z)**2 for z, _, _ in imu) / count),
                'pitch_rate_rms_radps': math.sqrt(math.fsum(w * w for _, w, _ in imu) / count),
            }
        else:
            result['imu_tracking'] = None
        result['blocked_cycles'] = sum(started <= t < active_end and s == 'BLOCKED' for t, s in states)
        cycle_rows = []
        for t, (v, w) in between(CMD, started - 20_000_000, active_end + 20_000_000):
            state_time, state = min(between(STATE, t - 20_000_000, t + 20_000_001),
                                    key=lambda pair: abs(pair[0] - t), default=(t, None))
            tracking = started <= state_time < active_end and state == 'TRACKING'
            cycle_rows.append((t, v, w, tracking))
        drops = [
            v0 - v1
            for (t0, v0, w0, tracking0), (t1, v1, w1, tracking1)
            in zip(cycle_rows, cycle_rows[1:])
            if tracking0 and tracking1 and 0 < t1 - t0 <= 1.5 * NANOSECONDS / rate
            and max(abs(w0), abs(w1)) >= bend_threshold and v0 > v1
        ]
        result['bend_cmd_drop_per_cycle_mps'] = absolute_stats(drops)
        result['last_tracking_cmd_mps'] = next(
            (v for _, v, _, tracking in reversed(cycle_rows) if tracking), None)
        result['stopped_pose'] = stopped_position(
            reached, end, rows[FEEDBACK], rows[POSE], times[POSE], frame, goal_xy
        ) if reached is not None else None

        samples = [
            sample for _, sample in between(METRICS, started - 20_000_000, active_end + 20_000_000)
            if sample['goal_stamp_ns'] == goal_stamp and sample['state'] == 'TRACKING'
            and not sample['brake']
        ]
        result['tracking_diagnostic_samples'] = len(samples)
        result['lateral_error_abs_m'] = absolute_stats([s['lateral_error_m'] for s in samples])
        result['heading_error_abs_deg'] = absolute_stats(
            [s['heading_error_rad'] for s in samples], 180 / math.pi)
        bend_samples = [s for s in samples if s['command_angular_radps'] is not None
                        and abs(s['command_angular_radps']) >= bend_threshold]
        result['bend_lateral_error_abs_m'] = absolute_stats(
            [s['lateral_error_m'] for s in bend_samples])
        result['bend_heading_error_abs_deg'] = absolute_stats(
            [s['heading_error_rad'] for s in bend_samples], 180 / math.pi)
        result['reference_curvature_abs_inv_m'] = absolute_stats(
            [s['reference_curvature_inv_m'] for s in samples])
        result['limit_reason_samples'] = dict(Counter(r for s in samples for r in s['limit_reasons']))
        revisions = {s['trajectory_revision']: s for _, s in between(METRICS, sent, active_end)
                     if s['trajectory_goal_stamp_ns'] == goal_stamp}
        result['observed_trajectory_events'] = dict(Counter(
            s['trajectory_event'] for s in revisions.values()))
        result['lqr_weights'] = [
            {'q': q, 'r': r} for q, r in sorted({(tuple(s['lqr_q']), tuple(s['lqr_r'])) for s in samples})
        ]
        missions.append(result)
    return {'bag': str(bag), 'tracking_metrics_messages': len(rows[METRICS]), 'goals': missions}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', type=Path, nargs='+')
    parser.add_argument('--bend-threshold', type=float, default=0.15, help='Bend threshold in rad/s')
    parser.add_argument('--rate', type=float, default=20.0, help='Tracking controller rate in Hz')
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0:
        parser.error('--rate requires a positive finite value')
    if not math.isfinite(args.bend_threshold) or args.bend_threshold <= 0:
        parser.error('--bend-threshold requires a positive finite value')
    try:
        reports = [summarize(bag, args.bend_threshold, args.rate) for bag in args.bags]
    except (sqlite3.Error, ValueError) as error:
        parser.error(str(error))
    print(json.dumps({'bend_threshold_radps': args.bend_threshold, 'nominal_tracking_rate_hz': args.rate,
                      'runs': reports}, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
