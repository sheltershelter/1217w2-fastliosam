"""Compare the legacy and terrain-coupled Lattice using the same ROS grid fixtures."""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import sys

import numpy as np
from nav_msgs.msg import OccupancyGrid
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "front_obstacle_replay"))
from closed_replay import Stepper, child, integrate


DT = 0.05
STAMP = 1_796_000_000_000_000_000
GOAL_X = 21.0
AXIS = np.linspace(-14.85, 14.85, 100)
GX, GY = np.meshgrid(AXIS, AXIS)
SAMPLE_X, SAMPLE_Y = np.meshgrid(np.linspace(-0.348, 0.348, 9), np.linspace(-0.29, 0.29, 9))


def scene(name, x, y):
    value = np.full(np.shape(x), 5, dtype=np.int8)
    if name in ("S1", "S1-soft"):
        value[(x >= 5) & (x < 16) & (y >= -2.5) & (y < 0.65)] = 60 if name == "S1" else 45
    elif name == "S2":
        value[(x >= 8) & (x < 13)] = 65
    elif name == "S3":
        value[(x >= 8) & (x < 10)] = -1
    elif name == "S4":
        value[(x >= 6) & (x < 16)] = 75
        value[(x >= 10) & (x < 11) & (np.abs(y) < 0.45)] = 100
        value[np.abs(y) > 3.5] = 100
    elif name == "blocked":
        value[(x >= 1.4) & (x < 2.4)] = 100
    return value


def vehicle_to_world(pose, x, y):
    sine, cosine = math.sin(pose[2]), math.cos(pose[2])
    return pose[0] + x * cosine - y * sine, pose[1] + x * sine + y * cosine


def quantile(values, q):
    return float(np.percentile(values, q)) if values else None


def run(build, params, out, name, mode, actuation_delay=0.0):
    route = [(float(x), 0.0, 0.0) for x in np.linspace(-1, GOAL_X, 111)]
    grid = OccupancyGrid()
    grid.info.resolution = 0.30
    grid.info.width = grid.info.height = 100
    grid.info.origin.position.x = grid.info.origin.position.y = -15.0
    pose = np.zeros(3)
    v = w = 0.0
    samples = []
    integrated_cost = 0.0
    stop_count = 0
    done = False
    last_offset_sign = 0
    switches = 0
    delay_steps = round(actuation_delay / DT)
    delayed_commands = deque([(0.0, 0.0)] * delay_steps)
    first_path_length = None
    previous_command_speed = 0.0
    flash_command = None
    with child(str(build / "replay_step"), "--ros-args", "--params-file", str(params),
               "-r", "/cmd_vel:=/offline/command", "-r", "/brake:=/offline/brake",
               log=out / f"{name}-{mode}.log", pipe=True) as proc:
        stepper = Stepper(proc)
        stepper.route(STAMP - 1, (GOAL_X, 0.0), route)
        for i in range(1200):
            now = STAMP + round(i * DT * 1e9)
            footprint = scene(name, *vehicle_to_world(pose, SAMPLE_X, SAMPLE_Y))
            center_cost = int(scene(name, pose[0], pose[1]))
            flash = name == "flash" and flash_command is None and pose[0] >= 5 and i % 2 == 0
            if i % 2 == 0:
                local = scene(name, *vehicle_to_world(pose, GX, GY))
                if flash:
                    local[(GX >= -0.6) & (GX < 1.8) & (np.abs(GY) < 1.2)] = -1
                reply = stepper.step(now, pose, v, w, grid, local)
                if first_path_length is None and len(reply["path"]) > 1:
                    first_path_length = sum(math.dist(a[:2], b[:2]) for a, b in zip(
                        reply["path"], reply["path"][1:]))
                if reply["offset"] and len(reply["offset"]) > 6:
                    offset_sign = int(np.sign(reply["offset"][5][1])) if abs(reply["offset"][5][1]) > 0.20 else 0
                    if offset_sign:
                        switches += bool(last_offset_sign and last_offset_sign != offset_sign)
                        last_offset_sign = offset_sign
            else:
                reply = stepper.step(now, pose, v, w)
            cmd_v, cmd_w = reply["actuation"]["v"], reply["actuation"]["w"]
            status = reply["control"]
            if flash:
                flash_command = {"before_mps": previous_command_speed, "after_mps": cmd_v,
                                 "terrain_limit_mps": status.get("terrain_target_speed_mps"),
                                 "brake": reply["actuation"]["brake"]}
            previous_command_speed = cmd_v
            samples.append({
                "time_s": i * DT, "pose": pose.tolist(), "v_mps": v,
                "command_v_mps": cmd_v, "command_w_radps": cmd_w, "cost": center_cost,
                "hard_contact": bool(np.any(footprint >= 99)),
                "unknown_contact": bool(np.any(footprint < 0)),
                "terrain_limit_mps": status.get("terrain_target_speed_mps"), "brake": reply["actuation"]["brake"],
                "state": status["state"], "planning_work_ms": reply.get("planning_timing", {}).get("work_ms"),
            })
            if status["state"].upper() == "REACHED":
                done = True
                break
            if i > 160 and v < 0.005 and cmd_v < 0.005:
                stop_count += 1
                if stop_count >= 80:
                    break
            else:
                stop_count = 0
            delayed_commands.append((cmd_v, cmd_w))
            applied_v, applied_w = delayed_commands.popleft()
            # Same rate-limited chassis in both branches. Braking does not
            # teleport the vehicle to zero speed.
            next_v = v + np.clip(applied_v - v, -0.40 * DT, 0.50 * DT)
            ds = (v + next_v) * 0.5 * DT
            integrated_cost += max(0, center_cost) * ds
            pose = integrate(pose, (v + next_v) * 0.5, (w + applied_w) * 0.5, DT)
            v, w = float(next_v), applied_w

    incoming = next((row for row in samples if row["pose"][0] >= 8), None)
    result = {
        "reached": done, "duration_s": samples[-1]["time_s"], "end_x_m": samples[-1]["pose"][0],
        "integrated_center_cost_m": integrated_cost, "offset_direction_switches": switches,
        "entry_8m_speed_mps": incoming["v_mps"] if incoming is not None else None,
        "peak_speed_before_6m_mps": max((s["v_mps"] for s in samples if s["pose"][0] < 6), default=0.0),
        "peak_speed_after_14m_mps": max((s["v_mps"] for s in samples if s["pose"][0] > 14), default=0.0),
        "hard_contact_samples": sum(row["hard_contact"] for row in samples),
        "unknown_contact_samples": sum(row["unknown_contact"] for row in samples),
        "unknown_contact_over_speed_samples": sum(
            row["unknown_contact"] and row["v_mps"] > 0.33 for row in samples),
        "planning_p95_ms": quantile([s["planning_work_ms"] for s in samples
                                     if s["planning_work_ms"] is not None], 95),
        "actuation_delay_s": delay_steps * DT,
        "first_path_length_m": first_path_length,
        "flash_command": flash_command,
    }
    (out / f"{name}-{mode}.json").write_text(json.dumps({"summary": result, "samples": samples}, indent=2) + "\n")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", required=True, type=Path)
    parser.add_argument("--params", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--scene", choices=["S1", "S1-soft", "S2", "S3", "S4", "blocked", "flash"], action="append")
    parser.add_argument("--actuation-delay", type=float, default=0.0)
    parser.add_argument("--mode", choices=["baseline", "terrain"], action="append")
    args = parser.parse_args()
    if not 0 <= args.actuation_delay <= 1:
        parser.error("--actuation-delay must be within [0, 1] seconds")
    args.out.mkdir(parents=True, exist_ok=True)
    config = yaml.safe_load(args.params.read_text())
    local = config["/local_planning"]["ros__parameters"]
    tracker = config["/path_follow"]["ros__parameters"]
    local["enable_terrain_trajectory"] = tracker["enable_terrain_trajectory"] = True
    local.update(terrain_cruise_speed_mps=float(tracker["desired_speed"]),
                 terrain_acceleration_mps2=float(tracker["max_acceleration"]),
                 terrain_deceleration_mps2=float(tracker["max_deceleration"]))
    terrain_params = args.out / "m2_params.yaml"
    terrain_params.write_text("# Offline Lattice test profile.\n" + yaml.safe_dump(config, sort_keys=False))
    results = {}
    for name in args.scene or ("S1", "S2", "S3", "S4"):
        results[name] = {}
        for mode in args.mode or ("baseline", "terrain"):
            one = run(args.build, args.params if mode == "baseline" else terrain_params,
                      args.out, name, mode, args.actuation_delay)
            print(name, mode, json.dumps(one), flush=True)
            results[name][mode] = one
        (args.out / "phase1_results.json").write_text(json.dumps(results, indent=2) + "\n")


if __name__ == "__main__":
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    main()
