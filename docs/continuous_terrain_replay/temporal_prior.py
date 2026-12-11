"""Evaluate a short-lived prior using earlier observed cells and recorded NDT poses."""
import argparse
import json
from pathlib import Path

import numpy as np

from phase0 import NDT, SCAN, RecordedBag, header_ns
from bag_data import cloud_xyz, yaw


def fuse(archive, poses, age_sec, minimum_votes, cost_floor):
    stamps = archive["stamps_ns"]
    grids = archive["grids"]
    resolution = float(archive["resolution"])
    ox, oy = archive["origin"]
    _, height, width = grids.shape
    row, col = np.indices((height, width))
    x = ox + (col + 0.5) * resolution
    y = oy + (row + 0.5) * resolution
    result = grids.copy()
    for i, (stamp, current, pose) in enumerate(zip(stamps, grids, poses)):
        if pose is None:
            continue
        blank = current < 0
        c, s = np.cos(pose[2]), np.sin(pose[2])
        wx, wy = pose[0] + x[blank] * c - y[blank] * s, pose[1] + x[blank] * s + y[blank] * c
        votes = np.zeros(len(wx), dtype=int)
        max_cost = np.full(len(wx), cost_floor, dtype=np.int8)
        blocked = np.zeros(len(wx), dtype=bool)
        for j in range(i - 1, -1, -1):
            if stamp - stamps[j] > age_sec * 1e9:
                break
            old = poses[j]
            if old is None:
                continue
            dx, dy = wx - old[0], wy - old[1]
            c, s = np.cos(old[2]), np.sin(old[2])
            ix = np.floor((dx * c + dy * s - ox) / resolution).astype(int)
            iy = np.floor((-dx * s + dy * c - oy) / resolution).astype(int)
            inside = (ix >= 0) & (ix < width) & (iy >= 0) & (iy < height)
            values = np.full(len(wx), -1, dtype=np.int8)
            values[inside] = grids[j, iy[inside], ix[inside]]
            soft = (values >= 0) & (values <= 98)
            votes[soft] += 1
            max_cost[soft] = np.maximum(max_cost[soft], values[soft])
            blocked |= values >= 99
        new_cells = current[blank].copy()
        supported = (votes >= minimum_votes) & ~blocked
        new_cells[supported] = max_cost[supported]
        result[i, blank] = new_cells
    return result


def dense_ground_prior(bag, archive, target_poses, messages, pose_times, age_sec, votes, cost_floor):
    scans = iter(sorted(bag.by_header_stamp(SCAN).items()))
    upcoming = next(scans, None)
    grids = archive["grids"]
    resolution = float(archive["resolution"])
    ox, oy = archive["origin"]
    _, height, width = grids.shape
    row, col = np.indices((height, width))
    x, y = ox + (col + 0.5) * resolution, oy + (row + 0.5) * resolution
    memory = {}
    result = grids.copy()
    age_ns = int(age_sec * 1e9)
    for i, (stamp, pose) in enumerate(zip(archive["stamps_ns"], target_poses)):
        while upcoming and upcoming[0] < stamp:
            ns, source = upcoming
            upcoming = next(scans, None)
            if stamp - ns > age_ns:
                continue
            j = int(np.argmin(np.abs(pose_times - ns)))
            if abs(pose_times[j] - ns) > 100_000_000:
                continue
            local_pose = messages[j].pose
            cloud = bag.read(source)
            if cloud.header.frame_id != "veh":
                continue
            points = cloud_xyz(cloud)
            keep = ((points[:, 0] >= 0.65) & (points[:, 0] <= 12.0) &
                    (np.abs(points[:, 1]) <= 3.0) & (np.abs(points[:, 2] + 0.1225) <= 0.10))
            gx, gy = points[keep, :2].T
            angle = yaw(local_pose.orientation)
            c, s = np.cos(angle), np.sin(angle)
            wx = local_pose.position.x + gx * c - gy * s
            wy = local_pose.position.y + gx * s + gy * c
            cells = np.unique(np.floor(np.column_stack((wx, wy)) / resolution).astype(int), axis=0)
            for cell in cells:
                key = tuple(cell)
                entry = memory.setdefault(key, [])
                entry.append(ns)
                if len(entry) > votes:
                    del entry[0]
        if pose is None:
            continue
        for key in [key for key, hits in memory.items() if hits[-1] < stamp - age_ns]:
            del memory[key]
        c, s = np.cos(pose[2]), np.sin(pose[2])
        candidates = np.argwhere((grids[i] < 0) & (x >= -1.0) & (x < 9.0) & (np.abs(y) < 3.0))
        for row, col in candidates:
            vx, vy = x[row, col], y[row, col]
            wx, wy = pose[0] + vx * c - vy * s, pose[1] + vx * s + vy * c
            hit = memory.get((int(np.floor(wx / resolution)), int(np.floor(wy / resolution))), [])
            if len(hit) >= votes and hit[-votes] >= stamp - age_ns:
                result[i, row, col] = cost_floor
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--bag", required=True, type=Path)
    p.add_argument("--maps", required=True, type=Path)
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--age", type=float, default=8.0)
    p.add_argument("--votes", type=int, default=2)
    p.add_argument("--cost-floor", type=int, default=20)
    p.add_argument("--dense", action="store_true", help="Use all earlier processed scans as direct ground evidence")
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    bag = RecordedBag(args.bag)
    try:
        messages = [bag.read(row) for row in bag.rows(NDT)]
        times = np.asarray([header_ns(pose.header) for pose in messages], dtype=np.int64)
        source = np.load(args.maps / "continuous_local_grids.npz")
        poses = []
        for stamp in source["stamps_ns"]:
            j = np.argmin(np.abs(times - stamp))
            pose = messages[j].pose
            poses.append(None if abs(times[j] - stamp) > 100_000_000 else
                         (pose.position.x, pose.position.y, yaw(pose.orientation)))
        grids = (dense_ground_prior(bag, source, poses, messages, times, args.age, args.votes, args.cost_floor)
                 if args.dense else fuse(source, poses, args.age, args.votes, args.cost_floor))
        np.savez_compressed(args.out / "continuous_local_grids.npz", grids=grids,
                            stamps_ns=source["stamps_ns"], origin=source["origin"], resolution=source["resolution"])
        # Keep the original branch exactly paired with the modified terrain branch.
        with np.load(args.maps / "baseline_local_grids.npz") as base:
            np.savez_compressed(args.out / "baseline_local_grids.npz", **dict(base))
        prior_unknown = (source["grids"] < 0).sum(axis=(1, 2))
        changed = ((source["grids"] < 0) & (grids >= 0)).sum(axis=(1, 2))
        summary = dict(frames=len(grids), invalid_pose_count=sum(pose is None for pose in poses),
                       median_unknown_before=float(np.median(prior_unknown)),
                       median_unknown_after=float(np.median(prior_unknown - changed)),
                       median_filled=float(np.median(changed)))
        (args.out / "temporal_prior.json").write_text(json.dumps(summary, indent=2) + "\n")
        print(json.dumps(summary), flush=True)
    finally:
        bag.close()


if __name__ == "__main__":
    main()
