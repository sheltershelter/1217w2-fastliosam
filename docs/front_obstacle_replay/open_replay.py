"""Compare detection regions on all recorded local-map inputs."""
import argparse
import csv
import ctypes
import gzip
import json
from pathlib import Path

import numpy as np

from bag_data import BAG, GRID, RAW, SCAN, WINDOWS, Bag, clock, reproject, time_ns


MODES = {"fixed": 1, "speed": 3, "swept": 7}
GROUND_Z = -0.1225


class Detector:
    def __init__(self, library, ground_z=GROUND_Z):
        self.ground_z = ground_z
        self.fn = ctypes.CDLL(str(library.resolve())).detect_zones
        xyz = np.ctypeslib.ndpointer(dtype=np.float32, ndim=2, flags="C_CONTIGUOUS")
        labels = np.ctypeslib.ndpointer(dtype=np.uint8, ndim=1, flags="C_CONTIGUOUS")
        self.fn.argtypes = [xyz, ctypes.c_size_t, xyz, ctypes.c_size_t,
                            ctypes.c_double, ctypes.c_double, ctypes.c_double, labels]
        self.fn.restype = None

    def __call__(self, raw, scan, v, w):
        labels = np.zeros(len(scan), dtype=np.uint8)
        roi = ((scan[:, 0] >= 0.24) & (scan[:, 0] <= 4.2) & (np.abs(scan[:, 1]) <= 2.25) &
               (scan[:, 2] >= self.ground_z - 0.05) & (scan[:, 2] <= self.ground_z + 0.88))
        candidates = np.ascontiguousarray(scan[roi], dtype=np.float32)
        if len(raw) and len(candidates):
            raw = np.ascontiguousarray(raw, dtype=np.float32)
            selected = np.zeros(len(candidates), dtype=np.uint8)
            self.fn(raw, len(raw), candidates, len(candidates), self.ground_z, v, w, selected)
            labels[roi] = selected
        return labels


def cell_indices(xy, info):
    origin = [info.origin.position.x, info.origin.position.y]
    # grid_map geometry uses the exact metric dimension, serialized resolution is float32.
    res = round(info.resolution, 6)
    cells = np.floor((xy.astype(np.float64) - origin) / res).astype(int)
    if not ((cells >= 0).all() and (cells < [info.width, info.height]).all()):
        raise ValueError("Detected return outside local map")
    return cells[:, 0] + info.width * cells[:, 1]


def classify(stamp):
    for name, (start, stop) in WINDOWS.items():
        if time_ns(start) <= stamp <= time_ns(stop):
            return name
    return "other"


def run(bag, detect, output):
    rows = []
    output.mkdir(parents=True, exist_ok=True)
    with gzip.open(output / "open_clusters.csv.gz", "wt", newline="") as file:
        clusters = csv.writer(file)
        clusters.writerow(["scan_ns", "receive_ns", "label", "x_veh", "y_veh", "z_veh", "x_map", "y_map", "cost"])
        for grid_locator in bag.scans[GRID][1]:
            stamp, received, _, _ = grid_locator
            raw_locator = bag.match(RAW, stamp)
            scan_locator = bag.match(SCAN, stamp)
            raw_on_time = bool(raw_locator and scan_locator and raw_locator[1] <= scan_locator[1])
            wheel = bag.wheels.at(scan_locator[1] if scan_locator else received)
            v, w = wheel[1] if wheel else (0.0, 0.0)
            track = bag.track.at(received)
            chassis = bag.chassis.at(received)
            row = dict(scan_ns=stamp, receive_ns=received, time=clock(received), scene=classify(received),
                       paired=bool(raw_locator and scan_locator), raw_before_pre=raw_on_time,
                       wheel_age_s=(received - wheel[0]) / 1e9 if wheel else None,
                       v=v, w=w, state=track[1]["state"] if track else "",
                       control_mode=chassis[1] if chassis else None,
                       recorded_brake=track[1]["brake"] if track else None)
            labels = None
            if row["paired"]:
                scan = bag.load_scan(scan_locator)
                raw = bag.load_raw(raw_locator)
                labels = detect(raw, scan, v, w)
            if labels is not None and np.any(labels):
                grid = bag.load(GRID, grid_locator)
                original = bag.ndt_at_scan(stamp)
                costs = np.asarray(grid.data)
                xmap = reproject(scan[labels != 0], original, (0, 0, 0)) if original else None
                ids = cell_indices(scan[labels != 0, :2], grid.info)
                for i, (label, p, cost) in enumerate(zip(labels[labels != 0], scan[labels != 0], costs[ids])):
                    xy = xmap[i, :2] if xmap is not None else (None, None)
                    clusters.writerow([stamp, received, int(label), *p.tolist(), *xy, int(cost)])
            for name, mask in {**MODES, "extension_only": 2, "sweep_only": 4}.items():
                select = (labels & mask) != 0 if labels is not None else None
                row[name + "_n"] = int(np.count_nonzero(select)) if select is not None else 0
                row[name + "_nearest_x"] = float(np.min(scan[select, 0])) if row[name + "_n"] else None
            rows.append(row)

    with (output / "open_frames.csv").open("w") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary = {"records": len(rows), "paired": sum(r["paired"] for r in rows),
               "raw_before_pre": sum(r["raw_before_pre"] for r in rows), "scenes": {}}
    for scene in (*WINDOWS, "other"):
        chosen = [r for r in rows if r["scene"] == scene and r["control_mode"] == 1 and
                  r["state"] in ("TRACKING", "BLOCKED") and r["paired"]]
        scene_summary = {"active_paired_frames": len(chosen), "turning": sum(abs(r["w"]) >= .10 for r in chosen)}
        for name in (*MODES, "extension_only", "sweep_only"):
            detected = [r for r in chosen if r[name + "_n"]]
            scene_summary[name] = dict(frames=len(detected), first=detected[0] if detected else None)
        summary["scenes"][scene] = scene_summary
    event_start, event_end = map(time_ns, ("13:59:21.000", "13:59:24.000"))
    events = []
    prior = None
    for receive, state in bag.track.rows:
        if not event_start <= receive <= event_end:
            continue
        new = (state["state"], state["brake"])
        if new != prior:
            events.append(dict(receive_ns=receive, time=clock(receive), state=new[0], brake=new[1],
                               reason=state["stop_reason"]))
            prior = new
    summary["recorded_tracking_transitions"] = events
    (output / "open_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, default=BAG)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    bag = Bag(args.bag)
    try:
        run(bag, Detector(args.build / "libreplay_detector.so"), args.out)
    finally:
        bag.close()


if __name__ == "__main__":
    main()
