"""Inspect local decisions at recorded poses with no simulated feedback into the bag."""
import argparse
from bisect import bisect_right
import json
import os
from pathlib import Path
import statistics

import numpy as np
from nav_msgs.msg import OccupancyGrid

from phase0 import GOAL, NDT, ROUTE, RecordedBag, header_ns
from phase1 import Stepper, child
from bag_data import yaw


def nearest(messages, stamp, time_of):
    times = [time_of(item) for item in messages]
    i = bisect_right(times, stamp)
    return min(messages[max(0, i - 1):i + 1], key=lambda item: abs(time_of(item) - stamp))


def samples(bag, baseline, continuous):
    poses = sorted((bag.read(row) for row in bag.rows(NDT)), key=lambda msg: header_ns(msg.header))
    wheels = sorted((bag.read(row) for row in bag.rows("/chassis/measured_twist")),
                    key=lambda msg: header_ns(msg.header))
    goals = {header_ns(goal.header): goal for goal in (bag.read(row) for row in bag.rows(GOAL))}
    states = sorted((json.loads(bag.read(row).data) for row in bag.rows("/tracking/metrics")),
                    key=lambda item: item["stamp_ns"])
    routes = [(row[0], bag.read(row)) for row in bag.rows(ROUTE)]
    assert np.array_equal(baseline["stamps_ns"], continuous["stamps_ns"])
    for i, stamp in enumerate(baseline["stamps_ns"]):
        state = nearest(states, stamp, lambda item: item["stamp_ns"])
        if state["state"].upper() != "TRACKING" or abs(state["stamp_ns"] - stamp) > 100_000_000:
            continue
        pose = nearest(poses, stamp, lambda m: header_ns(m.header))
        wheel = nearest(wheels, stamp, lambda m: header_ns(m.header))
        if abs(header_ns(pose.header) - stamp) > 100_000_000 or abs(header_ns(wheel.header) - stamp) > 120_000_000:
            continue
        active = [path for receive, path in routes if receive <= stamp and len(path.poses) >= 3 and
                  header_ns(path.header) == state["goal_stamp_ns"]]
        if not active or state["goal_stamp_ns"] not in goals:
            continue
        route = [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in active[-1].poses]
        goal = goals[state["goal_stamp_ns"]].pose.position
        x, y = pose.pose.position.x, pose.pose.position.y
        yield i, int(stamp), (x, y, yaw(pose.pose.orientation)), (wheel.twist.linear.x, wheel.twist.angular.z), (goal.x, goal.y), route


def run_case(binary, params, arrays, sample, log):
    i, ns, pose, wheel, goal, route = sample
    values = arrays["grids"][i]
    grid = OccupancyGrid()
    grid.info.height, grid.info.width = values.shape
    grid.info.resolution = float(arrays["resolution"])
    grid.info.origin.position.x, grid.info.origin.position.y = map(float, arrays["origin"])
    with child(str(binary), "--ros-args", "--params-file", str(params),
               "-r", "/cmd_vel:=/offline/command", "-r", "/brake:=/offline/brake",
               log=log, pipe=True) as proc:
        stepper = Stepper(proc)
        stepper.route(ns - 1, goal, route)
        output = stepper.step(ns, pose, *wheel, grid, values)
    status = output["control"]
    return dict(path_points=len(output["path"]), state=status["state"], stop_reason=status["stop_reason"],
                target_mps=status.get("terrain_target_speed_mps"), planning_ms=output["planning_timing"]["work_ms"])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for flag in ("binary", "bag", "baseline_params", "terrain_params", "maps", "out"):
        p.add_argument("--" + flag.replace("_", "-"), required=True, type=Path)
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    bag = RecordedBag(args.bag)
    base = np.load(args.maps / "baseline_local_grids.npz")
    terrain = np.load(args.maps / "continuous_local_grids.npz")
    try:
        selected = list(samples(bag, base, terrain))
        if not selected:
            raise RuntimeError("No recorded active-navigation frames matched all inputs")
        for archive in (base, terrain):
            assert archive["grids"].shape[0] == len(archive["stamps_ns"])
        # Materialize the compressed arrays once for the per-frame subprocesses.
        base, terrain = dict(base), dict(terrain)
        rows = []
        for sample in selected:
            i, ns, pose, wheel, goal, route = sample
            a = run_case(args.binary, args.baseline_params, base, sample, args.out / f"{i:03d}_baseline.log")
            b = run_case(args.binary, args.terrain_params, terrain, sample, args.out / f"{i:03d}_terrain.log")
            rows.append(dict(stamp_ns=ns, pose=pose, recorded_speed_mps=wheel[0], baseline=a, terrain=b))
        candidates = [r["terrain"]["target_mps"] for r in rows if r["terrain"]["path_points"] and
                      r["terrain"]["state"] == "TRACKING" and r["terrain"]["target_mps"] is not None]
        summary = dict(
            frames=len(rows),
            baseline_tracking=sum(r["baseline"]["state"] == "TRACKING" for r in rows),
            terrain_tracking=sum(r["terrain"]["state"] == "TRACKING" for r in rows),
            terrain_target_at_or_below_0_3=sum(0 < speed <= 0.300001 for speed in candidates),
            terrain_target_median_mps=statistics.median(candidates) if candidates else None,
        )
        (args.out / "field_probe.json").write_text(json.dumps(dict(summary=summary, frames=rows), indent=2) + "\n")
        print(json.dumps(summary), flush=True)
    finally:
        bag.close()


if __name__ == "__main__":
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    main()
