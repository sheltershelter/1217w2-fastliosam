"""Replay recorded raw lidar and timestamped localization through the isolated terrain stack."""
import argparse
from bisect import bisect_left
import json
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
import yaml

from phase0 import GLOBAL_CLOUD, LOCAL_GRID, NDT, RAW, SCAN, RecordedBag, Replay, cloud, cloud_xyz, costs, header_ns, stamp_msg
from closed_replay import child


CLASSIFIED = ("/all_lidars_preprocessed_ground_ros", "/all_lidars_preprocessed_without_ground_ros")


def field_inputs(bag, sample_stamps):
    raw = bag.by_header_stamp(RAW)
    raw_stamps = sorted(raw)
    matched = {}
    for stamp in sample_stamps:
        i = bisect_left(raw_stamps, stamp)
        nearest = min(raw_stamps[max(0, i - 1):i + 1], key=lambda ns: abs(stamp - ns))
        if abs(stamp - nearest) <= 2000:
            matched[nearest] = int(stamp)

    start, end = min(matched) - 8_000_000_000, max(matched)
    poses = bag.by_header_stamp(NDT)
    processed = bag.by_header_stamp(SCAN)
    return raw, matched, start, end, poses, processed


def replay_scans(replay, bag, inputs, spacing_ns):
    raw, matched, start, end, poses, processed = inputs
    clock_pub = replay.node.create_publisher(Clock, "/clock", 10)
    received = {}
    _subscriptions = [
        replay.node.create_subscription(PointCloud2, "/raw_replay" + topic,
            lambda msg, name=topic: received.update({name: (msg, time.monotonic())}), 1)
        for topic in (SCAN, *CLASSIFIED)]
    classified_pubs = {topic: replay.node.create_publisher(PointCloud2, topic, 1) for topic in CLASSIFIED}
    replay.wait(lambda: clock_pub.get_subscription_count() >= 2 and replay.raw.get_subscription_count() >= 2)
    replay.wait(lambda: all(replay.node.count_publishers("/raw_replay" + topic)
                            for topic in (SCAN, *CLASSIFIED)))
    clock_pub.publish(Clock(clock=stamp_msg(start)))
    replay.settle(0.02)
    replay.tf_static.publish(TFMessage(transforms=[
        t for row in bag.rows("/tf_static") for t in bag.read(row).transforms
        if t.child_frame_id != "veh"]))
    replay.set_map(bag.read(bag.rows(GLOBAL_CLOUD)[0]))
    grids, times, records, dropped = [], [], [], []
    retries = {"preprocess": 0, "map": 0}
    attempted = 0
    last = start - spacing_ns
    for ns, row in sorted(raw.items()):
        if ns < start or ns > end or (ns not in matched and ns - last < spacing_ns):
            continue
        attempted += 1
        last = ns
        raw_msg = bag.read(row)
        stamp = matched.get(ns, ns // 1000 * 1000)
        raw_msg.header.stamp = stamp_msg(stamp)
        clock_pub.publish(Clock(clock=stamp_msg(stamp)))
        replay.settle(0.004)
        callback_start = time.monotonic()
        published = stamp // 1000 * 1000
        for attempt in range(4):
            retries["preprocess"] += int(attempt > 0)
            replay.raw.publish(raw_msg)
            try:
                replay.wait(lambda: all(topic in received and header_ns(received[topic][0].header) == published
                                        for topic in (SCAN, *CLASSIFIED)), seconds=0.40)
                break
            except TimeoutError:
                continue
        else:
            dropped.append({"stamp_ns": stamp, "sampled": ns in matched, "reason": "preprocess_delivery"})
            continue
        preprocess_ms = (received[SCAN][1] - callback_start) * 1000
        classified = {topic: cloud(cloud_xyz(received[topic][0]),
                                   received[topic][0].header.frame_id, published)
                      for topic in CLASSIFIED}
        scan = received[SCAN][0]
        combined = cloud(cloud_xyz(scan), scan.header.frame_id, published)

        def send_map_inputs():
            for topic, pub in classified_pubs.items():
                pub.publish(classified[topic])
                replay.settle(0.004)
            replay.scan.publish(combined)

        send_map_inputs()
        pose_row = poses.get(published) or poses.get(stamp) or poses.get(ns)
        recorded_scan = processed.get(published) or processed.get(stamp)
        pose_delay = 0.0
        if pose_row:
            if recorded_scan:
                pose_delay = max(0.0, (pose_row[0] - recorded_scan[0]) / 1e9)
            replay.settle(min(pose_delay, 0.12))
            pose = bag.read(pose_row).pose
            replay.tf.publish(TFMessage(transforms=[replay.pose(published, pose)]))
        for attempt in range(3):
            if attempt:
                retries["map"] += 1
                send_map_inputs()
            try:
                replay.wait(lambda: replay.local_grid is not None and
                            header_ns(replay.local_grid.header) == published, seconds=0.30)
                break
            except TimeoutError:
                continue
        else:
            dropped.append({"stamp_ns": stamp, "sampled": ns in matched, "reason": "map_delivery"})
            continue
        if ns not in matched:
            continue
        local = replay.local_grid
        grid = costs(local).copy()
        cells_x = local.info.origin.position.x + (np.arange(local.info.width) + 0.5) * local.info.resolution
        cells_y = local.info.origin.position.y + (np.arange(local.info.height) + 0.5) * local.info.resolution
        near = grid[np.ix_(abs(cells_y) <= 2.0, (cells_x >= -0.8) & (cells_x <= 5.0))]
        body = grid[np.ix_(abs(cells_y) <= 0.29, abs(cells_x) <= 0.348)]
        times.append(stamp)
        grids.append(grid)
        records.append({"stamp_ns": stamp, "preprocess_roundtrip_ms": preprocess_ms,
                        "near_unknown_fraction": float(np.mean(near < 0)),
                        "body_unknown_cells": int(np.count_nonzero(body < 0)),
                        "exact_recorded_pose": pose_row is not None,
                        "recorded_pose_delay_ms": pose_delay * 1000 if pose_row else None})
    assert records, "No recorded raw scans matched the evaluation set"
    return local, times, grids, records, dropped, attempted, retries


def recorded_baseline(bag, count):
    raw = bag.by_header_stamp(RAW)
    stamps = {ns // 1000 * 1000 for ns in raw} | set(raw)
    grids = [(stamp, row) for stamp, row in sorted(bag.by_header_stamp(LOCAL_GRID).items())
             if stamp in stamps]
    if not grids:
        raise ValueError("No recorded occupancy grid shares its stamp with a raw scan")
    selected = [grids[i] for i in np.linspace(0, len(grids) - 1, min(count, len(grids)), dtype=int)]
    messages = [bag.read(row) for _, row in selected]
    def geometry(message):
        info = message.info
        return (info.origin.position.x, info.origin.position.y, info.resolution, info.height, info.width)
    origin_x, origin_y, resolution, *_ = geometry(messages[0])
    if any(geometry(message) != geometry(messages[0]) for message in messages):
        raise ValueError("Recorded baseline occupancy grids have different geometries")
    return {"grids": np.stack([costs(message) for message in messages]),
            "stamps_ns": np.asarray([stamp for stamp, _ in selected]),
            "origin": (origin_x, origin_y), "resolution": resolution}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("bag", "overlay", "params", "out"):
        parser.add_argument("--" + name, type=Path, required=True)
    baseline = parser.add_mutually_exclusive_group(required=True)
    baseline.add_argument("--sample-maps", type=Path)
    baseline.add_argument("--recorded-map-frames", type=int)
    parser.add_argument("--leaf", type=float, required=True)
    parser.add_argument("--reliable-scan", action="store_true", default=None)
    parser.add_argument("--legacy-ndt-cloud", action="store_true")
    parser.add_argument("--temporal", action="store_true")
    parser.add_argument("--sampling-sec", type=float, default=0.25)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if args.recorded_map_frames is not None and args.recorded_map_frames < 1:
        parser.error("--recorded-map-frames must be positive")
    config = yaml.safe_load(args.params.read_text())
    config["/grid_cost_map"]["ros__parameters"].update({"use_sim_time": True,
                                                       "enable_temporal_ground_prior": args.temporal})
    if args.reliable_scan is not None:
        config["/grid_cost_map"]["ros__parameters"]["terrain_reliable_scan_input"] = args.reliable_scan
    config["/global_planning"]["ros__parameters"]["use_sim_time"] = True
    profile = args.out / "map_params.yaml"
    profile.write_text(yaml.safe_dump(config, sort_keys=False))
    pkg = args.overlay / "lidar_preprocess"
    preprocess = pkg / "lib/lidar_preprocess/lidar_preprocess"
    static = pkg / "share/lidar_preprocess/config/static_params.yaml"
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    bag = RecordedBag(args.bag)
    try:
        if args.sample_maps:
            with np.load(args.sample_maps / "baseline_local_grids.npz") as archive:
                original_baseline = dict(archive)
        else:
            original_baseline = recorded_baseline(bag, args.recorded_map_frames)
        inputs = field_inputs(bag, original_baseline["stamps_ns"])
        rclpy.init(args=[])
        try:
            with child(str(preprocess), "--ros-args", "-p", f"staticyaml_dir:={static}",
                       "-p", f"ground_voxel_leaf_size:={args.leaf}", "-p", "use_sim_time:=true",
                       "-p", "use_autoware_scan_ground_filter:=true",
                       "-p", f"publish_legacy_ndt_cloud:={str(args.legacy_ndt_cloud).lower()}",
                       *[arg for topic in (SCAN, *CLASSIFIED) for arg in ("-r", f"{topic}:=/raw_replay{topic}")],
                       log=args.out / "preprocess.log"):
                with Replay(args.overlay, profile, args.out, "field", False).launch() as replay:
                    local, times, grids, records, dropped, attempted, retries = replay_scans(
                        replay, bag, inputs, round(args.sampling_sec * 1e9))
        finally:
            rclpy.try_shutdown()
    finally:
        bag.close()
    geometry = {"origin": (local.info.origin.position.x, local.info.origin.position.y),
                "resolution": local.info.resolution}
    baseline_indices = np.searchsorted(original_baseline["stamps_ns"], times)
    assert all(original_baseline["stamps_ns"][baseline_indices] == times)
    assert np.allclose(original_baseline["origin"], geometry["origin"])
    np.savez_compressed(args.out / "continuous_local_grids.npz", stamps_ns=times, grids=grids, **geometry)
    np.savez_compressed(args.out / "baseline_local_grids.npz", stamps_ns=times,
                        grids=original_baseline["grids"][baseline_indices], **geometry)
    summary = {"sampled_frames": len(records), "requested_frames": len(original_baseline["stamps_ns"]),
               "reliable_scan": config["/grid_cost_map"]["ros__parameters"].get("terrain_reliable_scan_input", False),
               "raw_inputs": attempted, "retries": retries, "legacy_ndt_cloud": args.legacy_ndt_cloud,
               "raw_spacing_s": args.sampling_sec, "ground_voxel_m": args.leaf, "temporal": args.temporal,
               "dropped_transmissions": len(dropped),
               "dropped_sampled_transmissions": sum(row["sampled"] for row in dropped),
               "exact_pose_fraction": float(np.mean([r["exact_recorded_pose"] for r in records])),
               "near_unknown_median": float(np.median([r["near_unknown_fraction"] for r in records])),
               "body_unknown_median_cells": float(np.median([r["body_unknown_cells"] for r in records])),
               "preprocess_roundtrip_p95_ms": float(np.percentile(
                   [r["preprocess_roundtrip_ms"] for r in records], 95))}
    (args.out / "summary.json").write_text(json.dumps(
        {"summary": summary, "frames": records, "dropped": dropped}, indent=2) + "\n")
    print(json.dumps(summary), flush=True)


if __name__ == "__main__":
    main()
