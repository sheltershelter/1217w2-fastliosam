"""Check that the offline fixed overlay matches the installed terrain node."""
import argparse
import json
import os
from pathlib import Path

import numpy as np
import rclpy

from bag_data import BAG, GRID, Bag, clock, time_ns
from closed_replay import PARAMS, Terrain, read_scans
from open_replay import Detector, cell_indices


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--domain", type=int, default=182)
    args = parser.parse_args()
    os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID=str(args.domain), RCUTILS_LOGGING_USE_STDOUT="0")
    args.out.mkdir(parents=True, exist_ok=True)
    bag = Bag(BAG)
    rclpy.init(args=[])
    try:
        sample = ["13:57:20.500", "13:58:50.500", "13:59:19.500", "13:59:21.544",
                  "13:59:21.948", "13:59:22.148", "13:59:22.329", "13:59:22.638",
                  "13:59:23.000", "13:59:25.000", "13:59:28.500", "13:59:35.000"]
        frames = []
        for t in sample:
            target = time_ns(t)
            candidate = read_scans(bag, target - 300_000_000, target + 300_000_000)
            frames.append(min(candidate, key=lambda f: abs(bag.match(GRID, f.stamp)[1] - target)))

        model = []
        result = []
        with Terrain(PARAMS, args.out) as terrain:
            detector = Detector(args.build / "libreplay_detector.so",
                                terrain.config["/grid_cost_map"]["ros__parameters"]["local_ground_z"])
            for scan in frames:
                grid = terrain.get(scan.points)
                base = np.array(grid.data, dtype=np.int8)
                gid = bag.match(GRID, scan.stamp)
                old = np.array(bag.load(GRID, gid).data, dtype=np.int8)
                marked = (detector(scan.raw, scan.points, 0.0, 0.0) & 1) != 0
                cells = np.unique(cell_indices(scan.points[marked, :2], grid.info))
                expected = base.copy()
                expected[cells] = 100
                model.append(expected)
                result.append(dict(time=clock(gid[1]), bag_base_different_cells=int(np.count_nonzero(base != old)),
                                   bag_base_max_abs_difference=int(np.max(np.abs(base.astype(int) - old.astype(int)))),
                                   marked_cells=len(cells), overlay_changes=int(np.count_nonzero(base != expected))))

        with Terrain(PARAMS, args.out, front=True) as terrain:
            for scan, expected, row in zip(frames, model, result):
                actual = np.array(terrain.get(scan.points, scan.raw).data, dtype=np.int8)
                row["installed_fixed_different_cells"] = int(np.count_nonzero(actual != expected))

        (args.out / "terrain_verification.json").write_text(json.dumps(result, indent=2) + "\n")
        if any(row["installed_fixed_different_cells"] for row in result):
            raise RuntimeError("Offline fixed overlay differs from the installed layer")
        print(f"{len(result)} frames match installed fixed layer cell for cell")
    finally:
        rclpy.try_shutdown()
        bag.close()


if __name__ == "__main__":
    main()
