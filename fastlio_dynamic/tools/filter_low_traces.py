"""Remove low transient returns near already-detected dynamic traces."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def read_pcd(path):
    with path.open("rb") as file:
        header = {}
        for line in file:
            parts = line.decode("ascii").split()
            if parts and not parts[0].startswith("#"):
                header[parts[0]] = parts[1:]
            if parts and parts[0] == "DATA":
                break
        if (header.get("DATA") != ["binary"] or
                header["FIELDS"][:4] != ["x", "y", "z", "intensity"] or
                set(header["TYPE"]) != {"F"} or set(header["SIZE"]) != {"4"} or
                set(header["COUNT"]) != {"1"}):
            raise ValueError(f"Expected float32 binary PCD: {path}")
        size = int(header["POINTS"][0])
        return np.fromfile(file, "<f4", size * len(header["FIELDS"])).reshape(size, -1)[:, :4]


def save_pcd(path, points):
    n = len(points)
    with path.open("wb") as file:
        file.write(("VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
                    f"COUNT 1 1 1 1\nWIDTH {n}\nHEIGHT 1\nPOINTS {n}\nDATA binary\n").encode())
        points.astype("<f4", copy=False).tofile(file)


def height_above_ground(points, ground):
    distance, near = cKDTree(ground[:, :2]).query(points[:, :2], k=12, workers=4)
    if len(ground) < 12: raise ValueError("Insufficient ground samples")
    z = ground[near, 2]
    height = points[:, 2] - np.median(z, axis=1)
    supported = (distance[:, -1] < .30) & (np.ptp(z, axis=1) < .055)
    return height, supported


def inspect_views(positions, frames, scan_dir):
    last_origin = np.full_like(positions, np.inf)
    crossings = np.zeros(len(positions), dtype=np.int16)
    hits = np.zeros_like(crossings)
    for t, x, y, z, roll, pitch, yaw in frames:
        rotation = Rotation.from_euler("xyz", [roll, pitch, yaw])
        offset = np.array([.1243, 0, .3013333333])
        origin = rotation.apply(offset) + [x, y, z]
        p = read_pcd(scan_dir / f"{t:.9f}.pcd")[:, :3]
        rays = rotation.apply(p - offset)
        ranges = np.linalg.norm(rays, axis=1)
        good = np.isfinite(ranges) & (ranges > 1.5)
        rays, ranges = rays[good], ranges[good]
        if len(ranges)<5: continue
        direction = rays / ranges[:, None]
        query = positions - origin
        distance = np.linalg.norm(query, axis=1)
        in_range = np.flatnonzero((distance > 1.5) & (distance < 12))
        if not len(in_range):
            continue
        nearby = cKDTree(rays).query(query[in_range], workers=4)[0] < .045
        hits[in_range[nearby]] += 1
        eligible = in_range[~nearby]
        if not len(eligible):
            continue
        q = query[eligible]
        angle, ids = cKDTree(direction).query(q / distance[eligible, None], k=5, workers=4)
        endpoint = ranges[ids]
        near_beam = angle * distance[eligible, None] < .035
        behind = np.any(near_beam & (endpoint > distance[eligible, None] + .28), axis=1)
        blocked = np.any(near_beam & (endpoint <= distance[eligible, None] + .10), axis=1)
        far_enough = np.linalg.norm(last_origin[eligible, :2] - origin[:2], axis=1) >= .6
        voted = eligible[behind & ~blocked & far_enough]
        crossings[voted] += 1
        last_origin[voted] = origin
    return hits, crossings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map_directory", type=Path)
    parser.add_argument("ground_reference", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    original = read_pcd(args.map_directory / "global.pcd")
    removed = read_pcd(args.map_directory / "dynamic_candidates.pcd")
    ground = read_pcd(args.ground_reference)
    frames = np.loadtxt(args.map_directory / "keyframe_pose.txt", ndmin=2)
    px = original[:, :3]
    near_path = cKDTree(frames[:, 1:3]).query(px[:, :2], workers=4)[0] < 1.6
    inside = np.flatnonzero(near_path)
    height, floor_ok = height_above_ground(px[inside], ground)
    gh, supported = height_above_ground(removed[:, :3], ground)
    high_dynamic = removed[supported & (gh >= .16) & (gh < 1.25), :2]
    low = inside[floor_ok & (height >= .06) & (height <= .15)]
    low = low[cKDTree(high_dynamic).query(px[low, :2], workers=4)[0] < .22]
    # Use 5 cm voxels so a low return does not have to share a vote with the road.
    _, inv, count = np.unique(np.floor(px[low] / .05).astype(int), axis=0,
                              return_inverse=True, return_counts=True)
    centers = np.column_stack([np.bincount(inv, weights=v) / count for v in px[low].T])
    hits, crossing = inspect_views(centers, frames, args.map_directory / "scans")
    accepted = (hits <= 2) & (crossing >= 3)
    deleted = low[accepted[inv]]
    kept = np.ones(len(px), dtype=bool)
    kept[deleted] = False
    args.output.mkdir(exist_ok=False, parents=True)
    save_pcd(args.output / "global.pcd", original[kept])
    save_pcd(args.output / "removed_low.pcd", original[deleted])
    print(f"input={len(px)} low candidates={len(low)} candidate voxels={len(centers)} "
          f"confirmed voxels={accepted.sum()} removed low={len(deleted)} retained={kept.sum()}")
    print("removed relative height quantiles (m)", np.quantile(
        height[np.searchsorted(inside, deleted)], [0, .5, 1]) if len(deleted) else "none")
    # Record separately which low points have insufficient evidence.
    if len(low):
        table = np.column_stack((centers, hits, crossing, accepted))
        np.savetxt(args.output / "evidence.csv", table, delimiter=",",
                   header="x,y,z,hit_frames,free_views,removed", comments="")
    fig, axes = plt.subplots(1, 2, figsize=(12, 5.8), layout="constrained")
    for ax, draw_deleted in zip(axes, [True, False]):
        mask = kept if not draw_deleted else np.ones(len(px), dtype=bool)
        background = inside[mask[inside]][::5]
        ax.scatter(*px[background, :2].T, s=.4, c="#678297", alpha=.35, lw=0)
        if draw_deleted:
            ax.scatter(*px[deleted, :2].T, s=5, c="#d9531d", lw=0, label="Removed low returns")
        ax.set(aspect="equal", xlim=(-3, 30), ylim=(-28, 4), xlabel="Map X (m)", ylabel="Map Y (m)")
        ax.grid(alpha=.22)
    axes[0].set_title(f"Current filtered map  |  {len(deleted):,} low points selected")
    axes[0].legend(loc="lower left")
    axes[1].set_title("After low transient filtering")
    fig.suptitle("Low returns 6–15 cm above local ground")
    fig.savefig(args.output / "low_comparison.png", dpi=160)


if __name__ == "__main__":
    main()
