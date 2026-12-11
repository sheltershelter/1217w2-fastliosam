#!/usr/bin/env python3
"""Analyze Stage 4 SCOUT MINI continuous-terrain calibration bags (height, braking, dropout, IMU)."""

import argparse
from bisect import bisect_left
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


NS = 1_000_000_000
BEIJING = timezone(timedelta(hours=8))

TOPICS = {
    "local_occ": "/grid_cost_map/local_occupancy_grid_map",
    "local_gm": "/grid_cost_map/local_grid_map",
    "cmd": "/cmd_vel",
    "brake": "/brake",
    "wheel": "/chassis/measured_twist",
    "state": "/tracking/state",
    "slp": "/local_planning/speed_limited_path",
    "imu": "/ins/imu",
    "imu_compat": "/imu/raw_data",
}


def iso_bj(ns):
    if ns is None:
        return None
    return datetime.fromtimestamp(ns / NS, BEIJING).isoformat(timespec="milliseconds")


def percentile(values, q):
    if values is None or len(values) == 0:
        return None
    return float(np.percentile(values, q))


def header_ns(header):
    return int(header.stamp.sec) * NS + int(header.stamp.nanosec)


def load_bag(bag_dir, needed_keys):
    files = sorted(bag_dir.glob("*.db3"))
    if not files:
        raise ValueError(f"No .db3 files found in {bag_dir}")
    wanted_topics = {TOPICS[k]: k for k in needed_keys}
    data = {k: [] for k in needed_keys}
    for db_path in files:
        with sqlite3.connect(db_path.resolve().as_uri() + "?mode=ro", uri=True) as conn:
            topic_map = {}
            for tid, name, typename in conn.execute("SELECT id, name, type FROM topics"):
                if name in wanted_topics:
                    topic_map[tid] = (wanted_topics[name], get_message(typename))
            if not topic_map:
                continue
            placeholders = ",".join("?" for _ in topic_map)
            sql = f"SELECT topic_id, timestamp, data FROM messages WHERE topic_id IN ({placeholders})"
            for tid, recv_ns, blob in conn.execute(sql, tuple(topic_map)):
                key, msg_type = topic_map[tid]
                msg = deserialize_message(blob, msg_type)
                data[key].append((int(recv_ns), msg))
    for key in data:
        data[key].sort(key=lambda row: row[0])
    return data


def analyze_height(data, roi, dead_m, lethal_m):
    x_min, x_max, y_min, y_max = roi
    elev_samples = []
    frame_max_elev = []
    occ_counts = {"unknown": 0, "zero": 0, "soft": 0, "hard": 0}
    occ_frames = 0

    for recv_ns, occ in data["local_occ"]:
        w, h = occ.info.width, occ.info.height
        if w == 0 or h == 0:
            continue
        res = occ.info.resolution
        ox, oy = occ.info.origin.position.x, occ.info.origin.position.y
        grid = np.asarray(occ.data, dtype=np.int16).reshape(h, w)
        xs = ox + (np.arange(w) + 0.5) * res
        ys = oy + (np.arange(h) + 0.5) * res
        sub = grid[np.ix_((ys >= y_min) & (ys <= y_max), (xs >= x_min) & (xs <= x_max))]
        if sub.size == 0:
            continue
        occ_frames += 1
        occ_counts["unknown"] += int(np.count_nonzero(sub < 0))
        occ_counts["zero"] += int(np.count_nonzero(sub == 0))
        occ_counts["soft"] += int(np.count_nonzero((sub >= 1) & (sub <= 98)))
        occ_counts["hard"] += int(np.count_nonzero(sub >= 99))

    gm_frames = 0
    for recv_ns, gm in data["local_gm"]:
        if "elevation" not in gm.layers:
            continue
        idx = list(gm.layers).index("elevation")
        arr = gm.data[idx]
        dims = [d.size for d in arr.layout.dim]
        if len(dims) != 2 or dims[0] == 0 or dims[1] == 0:
            continue
        # grid_map_ros serializes Eigen column-major: dim[0]=column_index (y), dim[1]=row_index (x).
        res = gm.info.resolution
        cx, cy = gm.info.pose.position.x, gm.info.pose.position.y
        lx, ly = gm.info.length_x, gm.info.length_y
        mat = np.asarray(arr.data, dtype=np.float32).reshape((dims[0], dims[1]))
        mat = np.roll(mat, -int(gm.outer_start_index), axis=0)
        mat = np.roll(mat, -int(gm.inner_start_index), axis=1)
        if arr.layout.dim[0].label == "row_index":
            mat = mat.T
        cols, rows = mat.shape
        px = cx + 0.5 * lx - (np.arange(rows) + 0.5) * res
        py = cy + 0.5 * ly - (np.arange(cols) + 0.5) * res
        sub = mat[np.ix_((py >= y_min) & (py <= y_max), (px >= x_min) & (px <= x_max))]
        finite = sub[np.isfinite(sub)]
        if finite.size == 0:
            continue
        gm_frames += 1
        elev_samples.append(finite)
        frame_max_elev.append(float(np.max(finite)))

    all_elev = np.concatenate(elev_samples) if elev_samples else np.array([], dtype=np.float32)
    return {
        "roi_veh_m": {"x": [x_min, x_max], "y": [y_min, y_max]},
        "thresholds_evaluated_m": {"dead": dead_m, "lethal": lethal_m},
        "local_grid_map_frames": gm_frames,
        "elevation_cells": int(all_elev.size),
        "elevation_m": {
            "p50": percentile(all_elev, 50),
            "p90": percentile(all_elev, 90),
            "p95": percentile(all_elev, 95),
            "p99": percentile(all_elev, 99),
            "max": float(np.max(all_elev)) if all_elev.size else None,
            "frame_max_p50": percentile(frame_max_elev, 50),
            "frame_max_p95": percentile(frame_max_elev, 95),
            "fraction_above_dead": float(np.mean(all_elev >= dead_m)) if all_elev.size else None,
            "fraction_above_lethal": float(np.mean(all_elev >= lethal_m)) if all_elev.size else None,
        },
        "local_occupancy_grid_frames": occ_frames,
        "local_occupancy_roi_cell_counts": occ_counts,
    }


def wheel_series(data):
    return [(t, float(msg.twist.linear.x)) for t, msg in data["wheel"]]


def analyze_braking(data, min_v0=0.25, stop_eps=0.03, decel_drop_eps=0.03):
    wheels = wheel_series(data)
    w_times = [t for t, _ in wheels]
    w_vals = [v for _, v in wheels]
    brakes = [(t, bool(msg.data)) for t, msg in data["brake"]]
    cmds = [(t, float(msg.linear.x)) for t, msg in data["cmd"]]

    # Detect brake rising edges (false -> true) while moving at >= min_v0.
    events = []
    last_event_end = -1
    for idx in range(1, len(brakes)):
        t_brk, val = brakes[idx]
        if not val or brakes[idx - 1][1] or t_brk <= last_event_end:
            continue
        wi = bisect_left(w_times, t_brk)
        if wi == 0 or wi >= len(w_times):
            continue
        # Look back up to 0.20 s for pre-brake steady wheel speed.
        v0_window = [w_vals[j] for j in range(max(0, wi - 6), wi + 1) if t_brk - w_times[j] <= 200_000_000]
        v0 = max(v0_window) if v0_window else w_vals[wi - 1]
        if v0 < min_v0:
            continue
        # Find earliest cmd_vel zero or sharp drop within 0.30 s before brake.
        ci = bisect_left([t for t, _ in cmds], t_brk)
        t_cmd_zero = t_brk
        for j in range(min(ci, len(cmds) - 1), -1, -1):
            if t_brk - cmds[j][0] > 300_000_000:
                break
            if cmds[j][1] <= 0.01:
                t_cmd_zero = cmds[j][0]
            else:
                break
        # Find first sustained wheel speed drop >= decel_drop_eps after t_cmd_zero.
        t_decel_start = None
        t_stopped = None
        stop_dist_m = 0.0
        prev_t, prev_v = t_cmd_zero, v0
        for j in range(wi, len(w_times)):
            tj, vj = w_times[j], max(0.0, w_vals[j])
            if tj - t_cmd_zero > 6 * NS:
                break
            dt = max(0.0, (tj - prev_t) / NS)
            stop_dist_m += 0.5 * (prev_v + vj) * dt
            prev_t, prev_v = tj, vj
            if t_decel_start is None and (v0 - vj) >= decel_drop_eps:
                t_decel_start = tj
            if vj <= stop_eps:
                t_stopped = tj
                break
        pure_delay_ms = (t_decel_start - t_cmd_zero) / 1e6 if t_decel_start is not None else None
        total_stop_ms = (t_stopped - t_cmd_zero) / 1e6 if t_stopped is not None else None
        decel_time_s = (t_stopped - t_decel_start) / NS if (t_stopped and t_decel_start and t_stopped > t_decel_start) else None
        eff_decel = v0 / decel_time_s if decel_time_s and decel_time_s > 0.05 else None
        events.append({
            "time_bj": iso_bj(t_brk),
            "v0_mps": round(v0, 4),
            "pure_actuation_delay_ms": round(pure_delay_ms, 1) if pure_delay_ms is not None else None,
            "cmd_to_stop_ms": round(total_stop_ms, 1) if total_stop_ms is not None else None,
            "wheel_integrated_stop_dist_m": round(stop_dist_m, 3) if t_stopped is not None else None,
            "effective_decel_mps2": round(eff_decel, 3) if eff_decel is not None else None,
        })
        last_event_end = t_stopped if t_stopped is not None else t_brk + 2 * NS

    delays = [e["pure_actuation_delay_ms"] for e in events if e["pure_actuation_delay_ms"] is not None]
    decels = [e["effective_decel_mps2"] for e in events if e["effective_decel_mps2"] is not None]
    return {
        "events_detected": len(events),
        "summary": {
            "pure_actuation_delay_ms_p50": percentile(delays, 50),
            "pure_actuation_delay_ms_p95": percentile(delays, 95),
            "effective_decel_mps2_min": min(decels) if decels else None,
            "effective_decel_mps2_p50": percentile(decels, 50),
            "suggested_terrain_reaction_time_sec": round((percentile(delays, 95) / 1000.0) + 0.05, 3) if delays else None,
            "suggested_terrain_deceleration_mps2": round(min(decels) * 0.80, 3) if decels else None,
        },
        "events": events,
    }


def analyze_dropout(data, timeout_sec=0.50, gap_detect_sec=0.40):
    maps = [(recv, header_ns(msg.header)) for recv, msg in data["local_occ"] if msg.info.width > 0]
    brakes = [(t, bool(msg.data)) for t, msg in data["brake"]]
    cmds = [(t, float(msg.linear.x)) for t, msg in data["cmd"]]
    states = [(t, msg.data) for t, msg in data["state"]]
    wheels = wheel_series(data)
    w_times = [t for t, _ in wheels]
    w_vals = [v for _, v in wheels]

    b_times = [t for t, _ in brakes]
    c_times = [t for t, _ in cmds]
    s_times = [t for t, _ in states]

    dropouts = []
    for i in range(1, len(maps)):
        prev_recv, prev_hdr = maps[i - 1]
        next_recv, _ = maps[i]
        gap_s = (next_recv - prev_recv) / NS
        if gap_s < gap_detect_sec:
            continue
        # Only count dropouts where controller was actively TRACKING at prev_recv.
        si = bisect_left(s_times, prev_recv)
        state_before = states[si - 1][1] if si > 0 else ""
        if not state_before.startswith("TRACKING"):
            continue
        # Find first brake=true + cmd==0 after prev_recv and before next_recv.
        bi = bisect_left(b_times, prev_recv)
        t_brake = None
        for j in range(bi, len(brakes)):
            if brakes[j][0] > next_recv:
                break
            if brakes[j][1]:
                t_brake = brakes[j][0]
                break
        ci = bisect_left(c_times, prev_recv)
        t_zero = None
        for j in range(ci, len(cmds)):
            if cmds[j][0] > next_recv:
                break
            if abs(cmds[j][1]) <= 1e-4:
                t_zero = cmds[j][0]
                break
        t_stop_cmd = max(t_brake, t_zero) if (t_brake and t_zero) else (t_brake or t_zero)
        t_timeout_deadline = prev_recv + int(round(timeout_sec * NS))

        t_wheel_decel = None
        t_wheel_zero = None
        if t_stop_cmd is not None:
            wi = bisect_left(w_times, t_stop_cmd)
            v0 = w_vals[wi - 1] if wi > 0 else 0.0
            for j in range(wi, len(w_times)):
                if w_times[j] - t_stop_cmd > 5 * NS:
                    break
                if t_wheel_decel is None and v0 - w_vals[j] >= 0.03:
                    t_wheel_decel = w_times[j]
                if abs(w_vals[j]) <= 0.03:
                    t_wheel_zero = w_times[j]
                    break

        dropouts.append({
            "last_good_map_bj": iso_bj(prev_recv),
            "map_gap_ms": round(gap_s * 1000.0, 1),
            "T1_last_good_to_brake_and_zero_ms": round((t_stop_cmd - prev_recv) / 1e6, 1) if t_stop_cmd else None,
            "T2a_timeout_deadline_to_brake_and_zero_ms": round((t_stop_cmd - t_timeout_deadline) / 1e6, 1) if t_stop_cmd else None,
            "T2b_brake_cmd_to_wheel_decel_ms": round((t_wheel_decel - t_stop_cmd) / 1e6, 1) if (t_wheel_decel and t_stop_cmd) else None,
            "T3_brake_cmd_to_wheel_stop_ms": round((t_wheel_zero - t_stop_cmd) / 1e6, 1) if (t_wheel_zero and t_stop_cmd) else None,
        })
    return {
        "configured_terrain_map_timeout_sec": timeout_sec,
        "dropout_windows_during_tracking": len(dropouts),
        "events": dropouts,
    }


def analyze_imu(data):
    imu_key = "imu" if data["imu"] else "imu_compat"
    imu_rows = data[imu_key]
    states = [(t, msg.data.partition(":")[0]) for t, msg in data["state"]]
    s_times = [t for t, _ in states]
    wheels = wheel_series(data)
    w_times = [t for t, _ in wheels]
    w_vals = [v for _, v in wheels]

    bins = {
        "0.10-0.40_mps": [],
        "0.40-0.65_mps": [],
        "0.65-1.00_mps": [],
        "gt_1.00_mps": [],
        "all_tracking": [],
    }
    for t, msg in imu_rows:
        si = bisect_left(s_times, t)
        if si == 0 or states[si - 1][1] != "TRACKING":
            continue
        az = float(msg.linear_acceleration.z)
        wy = float(msg.angular_velocity.y)
        if not (math.isfinite(az) and math.isfinite(wy)):
            continue
        wi = bisect_left(w_times, t)
        v = abs(w_vals[wi - 1]) if wi > 0 else 0.0
        bins["all_tracking"].append((az, wy))
        if 0.10 <= v < 0.40:
            bins["0.10-0.40_mps"].append((az, wy))
        elif 0.40 <= v < 0.65:
            bins["0.40-0.65_mps"].append((az, wy))
        elif 0.65 <= v <= 1.00:
            bins["0.65-1.00_mps"].append((az, wy))
        elif v > 1.00:
            bins["gt_1.00_mps"].append((az, wy))

    def summarize(samples):
        if not samples:
            return None
        az = np.asarray([s[0] for s in samples], dtype=float)
        wy = np.asarray([s[1] for s in samples], dtype=float)
        az_dm = az - np.mean(az)
        return {
            "samples": int(len(samples)),
            "vertical_accel_demeaned_rms_mps2": round(float(np.sqrt(np.mean(az_dm ** 2))), 4),
            "vertical_accel_demeaned_p95_abs_mps2": round(float(np.percentile(np.abs(az_dm), 95)), 4),
            "pitch_rate_rms_radps": round(float(np.sqrt(np.mean(wy ** 2))), 4),
            "pitch_rate_p95_abs_radps": round(float(np.percentile(np.abs(wy), 95)), 4),
        }

    return {
        "imu_topic": TOPICS[imu_key],
        "speed_bins": {k: summarize(v) for k, v in bins.items()},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="Path to ROS 2 SQLite bag directory")
    parser.add_argument("--mode", choices=("all", "height", "braking", "dropout", "imu"), default="all")
    parser.add_argument("--roi", nargs=4, type=float, default=[0.8, 5.5, -1.0, 1.0],
                        metavar=("X_MIN", "X_MAX", "Y_MIN", "Y_MAX"),
                        help="Vehicle-frame ROI for height calibration (default: 0.8 5.5 -1.0 1.0)")
    parser.add_argument("--dead-m", type=float, default=0.06)
    parser.add_argument("--lethal-m", type=float, default=0.15)
    parser.add_argument("--map-timeout-sec", type=float, default=0.50)
    parser.add_argument("--out", type=Path, default=None, help="Optional JSON output path")
    args = parser.parse_args()

    mode_keys = {
        "height": {"local_occ", "local_gm"},
        "braking": {"cmd", "brake", "wheel"},
        "dropout": {"local_occ", "cmd", "brake", "state", "wheel"},
        "imu": {"imu", "imu_compat", "state", "wheel"},
    }
    needed = set().union(*mode_keys.values()) if args.mode == "all" else mode_keys[args.mode]
    data = load_bag(args.bag, needed)

    report = {"bag": str(args.bag.resolve()), "mode": args.mode}
    if args.mode in ("all", "height"):
        report["height_calibration"] = analyze_height(data, args.roi, args.dead_m, args.lethal_m)
    if args.mode in ("all", "braking"):
        report["braking_calibration"] = analyze_braking(data)
    if args.mode in ("all", "dropout"):
        report["map_dropout_calibration"] = analyze_dropout(data, args.map_timeout_sec)
    if args.mode in ("all", "imu"):
        report["imu_calibration"] = analyze_imu(data)

    text = json.dumps(report, indent=2, ensure_ascii=False) + "\n"
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text)
    print(text)


if __name__ == "__main__":
    main()
