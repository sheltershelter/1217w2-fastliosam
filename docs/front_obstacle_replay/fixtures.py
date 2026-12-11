"""Left/right positive and near-side controls with known obstacle geometry."""
import json
import math

import numpy as np

from bag_data import NSEC, reproject, rotate, time_ns
from closed_replay import BODY, Scan, read_scans, run_case

RADIUS = 3.6
ENTRY_SPEED = 1.15
WARMUP = 3
DURATION = 5
POST_HALF = 0.025


def post(center, ground_z):
    a, b, z = np.meshgrid(np.linspace(-POST_HALF, POST_HALF, 5),
                          np.linspace(-POST_HALF, POST_HALF, 5), [0.25, 0.27, 0.29])
    return np.column_stack((center[0] + a.ravel(), center[1] + b.ravel(), ground_z + z.ravel()))


def choose_posts(reference, scan, detect, turn_sign):
    """Pre-register geometric labels from the clear baseline before any obstacle run."""
    rows = [r for r in reference["trace"] if r["phase"] == "closed"]
    poses = np.array([r["pose"] for r in rows])
    candidates = []
    for r in rows:
        if not (r["plan"] and 0 <= r["t_s"] <= 1.4 and abs(r["w"]) >= 0.13):
            continue
        pose = np.array(r["pose"])
        v, w = r["v"], r["w"]
        for time in (1.2, 1.5, 1.8, 2.0):
            angle = w * time
            future = (v / w) * np.array([math.sin(angle), 1 - math.cos(angle)])
            for longitudinal in (-0.20, 0.0, 0.20, 0.36):
                for lateral in np.linspace(-0.39, 0.39, 27):
                    p = future + np.array([longitudinal, lateral]) @ rotate(angle)
                    if not (0.36 <= p[0] <= 4.0 and abs(p[1]) >= 0.37):
                        continue
                    candidates.append((p @ rotate(pose[2]) + pose[:2], r))
    centers = np.array([c[0] for c in candidates])
    if not len(centers):
        raise RuntimeError("Clear-turn run did not produce any viable sweep targets")

    # Distance for all 25 known horizontal points of each static post across all poses.
    # Use the exact 5 by 5 planar footprint, independent of post's three heights.
    shifts = np.unique(post((0., 0.), 0.)[:, :2], axis=0)
    local = np.array([(centers - p[:2]) @ rotate(-p[2]) for p in poses])
    dx = np.abs(local[:, :, None, :] + np.array([shifts @ rotate(-p[2]) for p in poses])[:, None, :, :]) - BODY
    distance = np.linalg.norm(np.maximum(dx, 0), axis=-1) + np.minimum(np.max(dx, axis=-1), 0)
    time_dist = distance.min(axis=2)
    minimum = time_dist.min(axis=0)
    nearest = time_dist.argmin(axis=0)
    side = local[nearest, np.arange(len(centers)), 1] * turn_sign

    choices = {}
    for case, criteria, desired in (
        ("inner", (minimum < -0.04) & (side > 0.12), -0.11),
        ("side", (minimum >= 0.035) & (minimum <= 0.16), 0.065),
    ):
        ordering = sorted(np.flatnonzero(criteria), key=lambda i: (candidates[i][1]["t_s"], abs(minimum[i] - desired)))
        for idx in ordering:
            center, row = candidates[idx]
            obstacle = post(center, detect.ground_z)
            raw = reproject(scan.raw, scan.original, row["pose"])
            points = reproject(obstacle, (0, 0, 0), row["pose"])
            mask = detect(raw, points, row["v"], row["w"])
            if np.count_nonzero(mask & 4) < 12 or np.any(mask & 3):
                continue
            choices[case] = dict(center=center.tolist(), selected_detection_s=row["t_s"],
                                 clear_reference_gap_m=float(minimum[idx]), relative_turn_side=float(side[idx]),
                                 nearest_pose=poses[nearest[idx]].tolist())
            break
        if case not in choices:
            raise RuntimeError(f"Could not place a {case} post in the sweep under the registered constraints")

    side_case = choices["side"]
    pose = side_case["nearest_pose"]
    sign = math.copysign(1, side_case["relative_turn_side"] * turn_sign)
    far = np.asarray(side_case["center"]) + np.array([0., 0.6 * sign]) @ rotate(pose[2])
    choices["far"] = dict(center=far.tolist())
    return choices


def run_fixtures(bag, terrain, detector, args):
    a = time_ns("13:59:13.000")
    recorded = read_scans(bag, a, a + NSEC // 4)[-1]
    anchor = np.asarray(recorded.original)
    # Keep recorded ground returns. Remove objects from the background so the
    # labels for the inserted posts and the zero-obstacle control are known.
    ground = recorded.points[np.abs(recorded.points[:, 2] - detector.ground_z) < 0.065]
    start = a + 2 * NSEC
    free = start + WARMUP * NSEC
    end = free + DURATION * NSEC
    scans = [Scan(start - 1, recorded.stamp, recorded.original, recorded.raw, ground)]
    output = args.out

    for side, sign in (("left", 1), ("right", -1)):
        def on_arc(theta):
            local = RADIUS * np.array([math.sin(theta), sign * (1 - math.cos(theta))])
            xy = local @ rotate(anchor[2]) + anchor[:2]
            return np.r_[xy, anchor[2] + sign * theta]

        def state(ns):
            theta = (ns - free) / NSEC * ENTRY_SPEED / RADIUS
            return on_arc(theta), (ENTRY_SPEED, sign * ENTRY_SPEED / RADIUS)

        route = np.array([on_arc(t)[:2] for t in np.arange(-1.3, 1.41, 0.025)])
        tail = (on_arc(1.4)[2], route[-1])
        route = np.vstack((route, [tail[1] + np.array([d, 0]) @ rotate(tail[0])
                                   for d in np.arange(0.15, 8.01, 0.15)]))
        goal = route[-1]
        route = np.column_stack((route, np.zeros(len(route))))
        common = (start, free, end, goal, route, scans, state)
        dependencies = (terrain, detector, args.build, output, args.params)
        reference = run_case(f"{side}_clear", "swept", *common, np.empty((0, 2)), *dependencies, support=None)
        choices = choose_posts(reference, scans[0], detector, sign)
        (output / f"{side}_fixtures.json").write_text(json.dumps(choices, indent=2) + "\n")
        for case, placement in choices.items():
            fixture = post(placement["center"], detector.ground_z)
            obstacles = fixture[:, :2]
            for mode in args.mode or ("fixed", "speed", "swept"):
                run_case(f"{side}_{case}", mode, *common, obstacles, *dependencies,
                         fixture=fixture, support=None)
