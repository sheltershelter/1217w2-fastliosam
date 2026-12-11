"""Run native Nav2 MPPI against the same synthetic scenes as the Lattice."""
import argparse
import json
import math
import os
from pathlib import Path
import time

import numpy as np

from phase1 import (
    DT, GOAL_X, GX, GY, SAMPLE_X, SAMPLE_Y, Stepper, child, integrate,
    quantile, scene, vehicle_to_world,
)


def run(binary, params, out, name, realtime):
    pose = np.zeros(3)
    v = w = 0.0
    samples = []
    integrated_cost = 0.0
    done = False
    roundtrip = []
    deadline_misses = 0
    with child(str(binary), "--ros-args", "--params-file", str(params),
               log=out / f"{name}.log", pipe=True) as proc:
        stepper = Stepper(proc)
        probe = np.zeros_like(GX, dtype=np.int8)
        probe[0, :6] = [0, 1, 98, 99, 100, -1]
        check = stepper.send("0 0 0 0 0 " + probe.tobytes().hex())
        assert check["first_cells"] == [0, 1, 252, 254, 254, 255], check
        anchor = time.monotonic()
        for i in range(1200):
            if realtime:
                time.sleep(max(0.0, anchor + i * DT - time.monotonic()))
            start = time.monotonic()
            local = scene(name, *vehicle_to_world(pose, GX, GY))
            local_footprint = scene(name, *vehicle_to_world(pose, SAMPLE_X, SAMPLE_Y))
            center_cost = int(scene(name, pose[0], pose[1]))
            reply = stepper.send(" ".join(map(str, [*pose, v, w, local.tobytes().hex()])))
            received = time.monotonic()
            roundtrip.append(1000.0 * (received - start))
            if realtime and received > anchor + (i + 1) * DT:
                deadline_misses += 1
            reply.pop("first_cells")
            samples.append(dict(time_s=i * DT, pose=pose.tolist(), v_mps=v, cost=center_cost,
                                hard_contact=bool(np.any(local_footprint >= 99)),
                                unknown_contact=bool(np.any(local_footprint < 0)), **reply))
            if math.hypot(pose[0] - GOAL_X, pose[1]) <= 1.0:
                done = True
                break
            if i >= 240 and max(s["v_mps"] for s in samples[-80:]) < 0.005:
                break
            next_v = v + np.clip(reply["v"] - v, -0.40 * DT, 0.50 * DT)
            next_w = w + np.clip(reply["w"] - w, -0.30 * DT, 0.30 * DT)
            integrated_cost += max(0, center_cost) * (v + next_v) * 0.5 * DT
            pose = integrate(pose, (v + next_v) * 0.5, (w + next_w) * 0.5, DT)
            v, w = float(next_v), float(next_w)
    entry = next((s for s in samples if s["pose"][0] >= 8.0), None)
    result = {
        "reached": done, "duration_s": samples[-1]["time_s"], "end_x_m": samples[-1]["pose"][0],
        "integrated_center_cost_m": integrated_cost,
        "entry_8m_speed_mps": None if entry is None else entry["v_mps"],
        "hard_contact_samples": sum(s["hard_contact"] for s in samples),
        "unknown_contact_samples": sum(s["unknown_contact"] for s in samples),
        "unknown_contact_over_speed_samples": sum(s["unknown_contact"] and s["v_mps"] > 0.33 for s in samples),
        "controller_p95_ms": quantile([s["controller_ms"] for s in samples], 95),
        "roundtrip_p95_ms": quantile(roundtrip, 95),
        "real_time_deadline_misses": deadline_misses if realtime else None,
        "invalid_commands": sum(not s["valid"] for s in samples),
        "braking_limit_active_steps": sum(s["v"] + 1e-5 < s["raw_v"] for s in samples),
    }
    (out / f"{name}.json").write_text(json.dumps({"summary": result, "samples": samples}, indent=2) + "\n")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", required=True, type=Path)
    parser.add_argument("--params", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--scene", choices=["S1", "S1-soft", "S2", "S3", "S4"], action="append")
    parser.add_argument("--realtime", action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    results = {}
    for name in args.scene or ("S1", "S2", "S3", "S4"):
        results[name] = run(args.binary, args.params, args.out, name, args.realtime)
        print(name, json.dumps(results[name]), flush=True)
        (args.out / "phase2_results.json").write_text(json.dumps(results, indent=2) + "\n")


if __name__ == "__main__":
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    main()
