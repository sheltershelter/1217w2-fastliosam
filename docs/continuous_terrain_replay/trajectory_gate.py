"""Exercise curvature, delayed speed limits and a feasible outside detour."""
import argparse
import math
from pathlib import Path

import numpy as np

from field_probe import run_case
from phase1 import GX, GY, STAMP, OccupancyGrid, Stepper, child, run


def check_curve_ceiling(binary, profile, out):
    grid = OccupancyGrid()
    grid.info.resolution = .30
    grid.info.width = grid.info.height = 100
    grid.info.origin.position.x = grid.info.origin.position.y = -15.
    flat = np.zeros(GX.shape, dtype=np.int8)
    flash = flat.copy()
    flash[(GX > -.6) & (GX < 1.8) & (np.abs(GY) < 1.2)] = -1
    radius = 30.

    def pose(distance):
        angle = distance / radius
        return radius * math.sin(angle), radius * (1 - math.cos(angle)), angle

    route = [(*pose(station)[:2], 0.) for station in np.arange(-1., 36., .20)]
    with child(str(binary), "--ros-args", "--params-file", str(profile),
               "-r", "/cmd_vel:=/offline/command", "-r", "/brake:=/offline/brake",
               log=out / "curve-flash.log", pipe=True) as process:
        stepper = Stepper(process)
        stepper.route(STAMP - 1, route[-1][:2], route)
        previous_v = 0.
        for i in range(111):
            inputs = (grid, flash if i == 110 else flat) if i % 2 == 0 else ()
            reply = stepper.step(STAMP + i * 50_000_000, pose(i * .05 * 1.65), 1.65, 1.65 / radius, *inputs)
            if i == 110:
                break
            previous_v = reply["actuation"]["v"]
    metrics = reply["control"]
    measured = reply["actuation"]
    assert metrics["state"] == "TRACKING" and not measured["brake"], reply
    assert abs(metrics["reference_curvature_inv_m"]) > .001, metrics
    assert abs(metrics["terrain_target_speed_mps"] - .30) < 1e-6, metrics
    assert abs(metrics["reference_speed_mps"] - measured["v"]) < 1e-6, metrics
    assert abs(previous_v - measured["v"] - .06) < 1e-6, metrics
    print(f"Curve flash kept feedforward and command at {measured['v']:.3f} m/s.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("binary", "params", "out"):
        parser.add_argument("--" + name, required=True, type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    scenarios = {}
    for case in ("S1-soft", "S2", "S3", "S4", "flash", "blocked"):
        row = run(args.binary.parent, args.params, args.out, case, "terrain", 0.30)
        scenarios[case] = row
        assert row["hard_contact_samples"] == 0 and row["unknown_contact_over_speed_samples"] == 0, row
        if case != "blocked":
            assert row["reached"], row
    assert scenarios["S2"]["entry_8m_speed_mps"] <= 0.88
    assert scenarios["S3"]["entry_8m_speed_mps"] <= 0.33
    assert scenarios["blocked"]["end_x_m"] == 0 and scenarios["blocked"]["planning_p95_ms"] < 40
    flash = scenarios["flash"]["flash_command"]
    assert abs(flash["after_mps"] - flash["before_mps"] + 0.06) < 1e-6 and not flash["brake"], flash

    radius = 2.5
    bend = math.pi * radius / 2
    route = []
    for station in np.arange(-1.0, bend + 18, 0.15):
        if station < 0:
            x, y = station, 0.0
        elif station < bend:
            x = radius * math.sin(station / radius)
            y = radius * (1 - math.cos(station / radius))
        else:
            x, y = radius, radius + station - bend
        route.append((x, y, 0.0))
    grid = np.zeros(GX.shape, dtype=np.int8)
    grid[(GX > 1.5) & (GX < 3.0) & (np.abs(GY - 0.2) < 0.35)] = 100
    row = run_case(args.binary, args.params, {"grids": [grid], "resolution": .30, "origin": (-15, -15)},
                   (0, STAMP, (0, 0, 0), (.45, 0), route[-1][:2], route), args.out / "outside-bend.log")
    assert row["state"] == "TRACKING" and row["path_points"] > 2, row
    print("Delayed terrain scenarios and the outside detour passed.", row)
    check_curve_ceiling(args.binary, args.params, args.out)


if __name__ == "__main__":
    main()
