"""Check map dropout and obstacle recovery through normal ROS messages."""
import argparse
import json
import os
from pathlib import Path

from nav_msgs.msg import OccupancyGrid
import numpy as np
import yaml

from phase1 import DT, GOAL_X, GX, GY, STAMP, Stepper, child


def run(binary, params, out, case):
    grid = OccupancyGrid()
    grid.info.resolution = 0.30
    grid.info.width = grid.info.height = 100
    grid.info.origin.position.x = grid.info.origin.position.y = -15.0
    clear = np.zeros(GX.shape, dtype=np.int8)
    obstacle = clear.copy()
    obstacle[(GX > 0.30) & (GX < 0.85) & (np.abs(GY) < 0.4)] = 100
    route = [(float(x), 0.0, 0.0) for x in np.linspace(-1.0, GOAL_X, 111)]
    rows = []
    pose_x = speed = 0.0
    with child(str(binary), "--ros-args", "--params-file", str(params),
               "-r", "/cmd_vel:=/offline/command", "-r", "/brake:=/offline/brake",
               log=out / f"{case}.log", pipe=True) as process:
        stepper = Stepper(process)
        stepper.route(STAMP - 1, (GOAL_X, 0.0), route)
        for i in range(125):
            stamp = STAMP + i * 50_000_000
            pose = (pose_x, 0.0, 0.0)
            if i % 2:
                reply = stepper.step(stamp, pose, speed, 0.0)
            elif case == "dropout" and i > 40:
                reply = stepper.step(stamp, pose, speed, 0.0, plan_without_map=True)
            elif case == "recovery":
                occupied = 42 <= i < 70
                # The occupancy grid clears first, but the measured low return
                # remains unavailable until t=4.0 s.
                reply = stepper.step(stamp, pose, speed, 0.0, grid, obstacle if occupied else clear,
                                     ground_observed=i < 70 or i >= 80)
            else:
                reply = stepper.step(stamp, pose, speed, 0.0, grid, clear)
            command = reply["actuation"]
            rows.append({"step": i, "stamp_ns": stamp, "state": reply["control"]["state"],
                         "speed_limited_path": reply.get("speed_limited_path"), **command})
            next_speed = 0.0 if command["brake"] and case == "recovery" else speed + float(np.clip(
                command["v"] - speed, -0.40 * DT, 0.50 * DT))
            pose_x += (speed + next_speed) * DT / 2
            speed = next_speed

    (out / f"{case}.json").write_text(json.dumps(rows, indent=2) + "\n")
    assert rows[40]["v"] > 0.30 and not rows[40]["brake"], rows[40]
    if case == "dropout":
        stopped = next(row for row in rows[41:] if row["brake"] and row["v"] == row["w"] == 0)
        latency_ms = (stopped["step"] - 40) * 50
        assert 0 < latency_ms <= 550, stopped
        assert all(row["brake"] for row in rows[stopped["step"]:])
        print(f"last valid map to zero and brake: {latency_ms} ms")
    else:
        assert all(row["brake"] and row["v"] == 0 for row in rows[42:110])
        resumed = next(row for row in rows[110:] if not row["brake"] and row["v"] > 0.0)
        assert resumed["step"] <= 112, resumed
        trajectory = resumed["speed_limited_path"]
        assert trajectory["map_stamp_ns"] == resumed["stamp_ns"], trajectory
        assert trajectory["goal_stamp_ns"] == STAMP - 1 and trajectory["points"] >= 2, trajectory
        assert 0.0 < trajectory["target_mps"] <= 0.8, trajectory
        assert resumed["v"] <= 0.025001, resumed
        assert all(row["v"] - last["v"] <= 0.025001 for last, row in zip(
            rows[resumed["step"] - 1:], rows[resumed["step"]:]))
        print(f"same goal resumed {resumed['step'] * 50 - 4000} ms after verified clear ground, "
              f"first command {resumed['v']:.3f} m/s, terrain target {trajectory['target_mps']:.3f} m/s")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("binary", "params", "out"):
        parser.add_argument("--" + name, type=Path, required=True)
    parser.add_argument("--case", choices=("recovery", "dropout"), required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    config = yaml.safe_load(args.params.read_text())
    if args.case == "recovery":
        config["/local_planning"]["ros__parameters"]["enable_front_obstacle_auto_resume"] = True
    profile = args.out / f"{args.case}.yaml"
    profile.write_text(yaml.safe_dump(config, sort_keys=False))
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    run(args.binary, profile, args.out, args.case)


if __name__ == "__main__":
    main()
