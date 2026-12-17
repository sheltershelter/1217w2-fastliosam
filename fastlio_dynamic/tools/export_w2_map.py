#!/usr/bin/env python3
"""Export a FAST-LIO-SAM map directory into a W2 ndt_localizer map package.

Outputs exactly 3 files into --output (staged atomically; never overwrites an
existing valid map on failure):
  - global.pcd
  - config.yaml
  - calibration_summary.txt
"""
from __future__ import annotations

import argparse
import hashlib
import math
import os
import shutil
import sqlite3
import sys
import tempfile
from pathlib import Path

import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from scipy.optimize import least_squares
from sensor_msgs.msg import Imu, NavSatFix

# Static TF from ros2_ws/src/common/launch/sensors_static_tf.launch.py:
#   veh -> imu_link = (-0.1273, 0.0, 0.2511666667), rpy = (0, 0, 0)
# Therefore imu_link -> veh = (+0.1273, 0.0, -0.2511666667).
T_IMU_TO_VEH = np.array([0.1273, 0.0, -0.2511666667], dtype=np.float64)

# Constants matching ndt_localizer_core.cpp exactly.
EARTH_RADIUS_M = 6371000.0
DEG2RAD = math.pi / 180.0


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def pcd_point_count(path: Path) -> int:
    with path.open("rb") as f:
        for line in f:
            if line.startswith(b"POINTS "):
                return int(line.split()[1])
            if line.startswith(b"DATA "):
                break
    raise RuntimeError(f"Cannot parse POINTS header from {path}")


def euler_zyx_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ], dtype=np.float64)


def resolve_keyframes_dir(map_dir: Path) -> Path:
    resolved = map_dir.resolve()
    if (resolved / "global.pcd").is_file() and (resolved / "keyframe_pose.txt").is_file():
        return resolved
    nested = resolved / "RESULTS" / "KEY_FRAMES"
    if (nested / "global.pcd").is_file() and (nested / "keyframe_pose.txt").is_file():
        return nested
    raise RuntimeError(
        f"Cannot find global.pcd and keyframe_pose.txt under {map_dir} (or RESULTS/KEY_FRAMES)"
    )


def load_keyframes_veh(kf_pose_path: Path) -> np.ndarray:
    """Return Nx5 array: [stamp, veh_x, veh_y, veh_z, yaw]."""
    raw = np.loadtxt(kf_pose_path, ndmin=2)
    if raw.shape[1] < 7:
        raise RuntimeError(f"Unexpected keyframe_pose.txt shape {raw.shape}; expected >=7 columns")
    raw = raw[np.argsort(raw[:, 0])]
    out = np.zeros((len(raw), 5), dtype=np.float64)
    for i, row in enumerate(raw):
        t, x, y, z, roll, pitch, yaw = row[:7]
        R = euler_zyx_to_rot(roll, pitch, yaw)
        p_veh = np.array([x, y, z], dtype=np.float64) + R @ T_IMU_TO_VEH
        out[i] = (t, p_veh[0], p_veh[1], p_veh[2], yaw)
    return out


def load_bag_gnss_and_imu(bag_dir: Path):
    meta_path = bag_dir / "metadata.yaml"
    if not meta_path.is_file():
        raise RuntimeError(f"Bag missing metadata.yaml: {meta_path}")
    meta = yaml.safe_load(meta_path.read_text())["rosbag2_bagfile_information"]
    if meta.get("storage_identifier") != "sqlite3" or meta.get("compression_format"):
        raise RuntimeError("Only uncompressed sqlite3 ROS 2 bags are supported")
    parts = [bag_dir / rel for rel in meta["relative_file_paths"]]
    if not parts or not all(p.is_file() for p in parts):
        raise RuntimeError(f"Missing .db3 parts in {bag_dir}")

    gnss_rows = []
    imu_rows = []
    for db in parts:
        conn = sqlite3.connect(db.as_uri() + "?mode=ro", uri=True)
        try:
            topics = dict(conn.execute("SELECT name, id FROM topics").fetchall())
            gid = topics.get("/gnss")
            if gid is not None:
                for (blob,) in conn.execute(
                    "SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp", (gid,)
                ):
                    m = deserialize_message(bytes(blob), NavSatFix)
                    if m.status.status < 0:
                        continue
                    if not all(math.isfinite(v) for v in (m.latitude, m.longitude, m.altitude)):
                        continue
                    if abs(m.latitude) > 90.0 or abs(m.longitude) > 180.0:
                        continue
                    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                    if t > 0:
                        gnss_rows.append((t, m.latitude, m.longitude, m.altitude))
            iid = topics.get("/imu/raw_data")
            if iid is not None:
                for (blob,) in conn.execute(
                    "SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp", (iid,)
                ):
                    m = deserialize_message(bytes(blob), Imu)
                    q = m.orientation
                    n2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
                    if not (0.9 < n2 < 1.1):
                        continue
                    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                    if t > 0:
                        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                        imu_rows.append((t, yaw))
        finally:
            conn.close()

    if len(gnss_rows) < 10:
        raise RuntimeError(f"Too few valid /gnss messages in {bag_dir}: {len(gnss_rows)}")
    if len(imu_rows) < 10:
        raise RuntimeError(f"Too few valid /imu/raw_data messages in {bag_dir}: {len(imu_rows)}")

    gnss = np.array(sorted(gnss_rows, key=lambda r: r[0]), dtype=np.float64)
    imu = np.array(sorted(imu_rows, key=lambda r: r[0]), dtype=np.float64)
    # Deduplicate non-increasing timestamps
    gnss = gnss[np.concatenate(([True], np.diff(gnss[:, 0]) > 0))]
    imu = imu[np.concatenate(([True], np.diff(imu[:, 0]) > 0))]
    return gnss, imu


def ndt_2d_rigid_fit(enu_pts: np.ndarray, map_pts: np.ndarray, centered: bool = True):
    """Replica of NdtLocalizer::load_ins_guess_calibration.

    centered=True:  current source with calibration_valid=true (mean-centered).
    centered=False: legacy/installed binary mode (first waypoint as origin).
    """
    if centered:
        enu_c = enu_pts.mean(axis=0)
        map_c = map_pts.mean(axis=0)
        start_idx = 0
        min_norm = 10.0
    else:
        enu_c = np.zeros(2, dtype=np.float64)
        map_c = map_pts[0].copy()
        start_idx = 1
        min_norm = 1.0
    de = enu_pts[start_idx:] - enu_c
    dm = map_pts[start_idx:] - map_c
    dot_sum = float(np.sum(de[:, 0] * dm[:, 0] + de[:, 1] * dm[:, 1]))
    cross_sum = float(np.sum(de[:, 0] * dm[:, 1] - de[:, 1] * dm[:, 0]))
    if not math.isfinite(dot_sum) or not math.isfinite(cross_sum) or math.hypot(dot_sum, cross_sum) < min_norm:
        raise RuntimeError(f"NDT 2D rigid fit degenerate (centered={centered}, norm < {min_norm})")
    angle = math.atan2(cross_sum, dot_sum)
    c, s = math.cos(angle), math.sin(angle)
    R2 = np.array([[c, -s], [s, c]], dtype=np.float64)
    origin = map_c - R2 @ enu_c
    pred = enu_pts @ R2.T + origin
    errs = np.linalg.norm(pred - map_pts, axis=1)
    rmse = float(np.sqrt(np.mean(errs ** 2)))
    p95 = float(np.percentile(errs, 95))
    max_err = float(np.max(errs))
    return angle, origin, rmse, p95, max_err, errs


def fit_lever_arm_diagnostic(enu_pts: np.ndarray, map_pts: np.ndarray, map_yaws: np.ndarray, init_angle: float, init_origin: np.ndarray):
    """5-DOF soft-L1 fit: [angle, tx, ty, lx, ly] to diagnose GNSS lever arm & yaw offset."""
    def residual(v):
        a, tx, ty, lx, ly = v
        ca, sa = math.cos(a), math.sin(a)
        cy, sy = np.cos(map_yaws), np.sin(map_yaws)
        px = tx + ca * enu_pts[:, 0] - sa * enu_pts[:, 1] + cy * lx - sy * ly
        py = ty + sa * enu_pts[:, 0] + ca * enu_pts[:, 1] + sy * lx + cy * ly
        return np.column_stack((px - map_pts[:, 0], py - map_pts[:, 1])).ravel()

    fit = least_squares(
        residual,
        [init_angle, float(init_origin[0]), float(init_origin[1]), 0.0, 0.0],
        loss="soft_l1",
        f_scale=0.15,
    )
    res_xy = residual(fit.x).reshape(-1, 2)
    errs = np.linalg.norm(res_xy, axis=1)
    rank = int(np.linalg.matrix_rank(fit.jac))
    return {
        "success": bool(fit.success),
        "rank": rank,
        "angle_deg": math.degrees(float(fit.x[0])),
        "tx": float(fit.x[1]),
        "ty": float(fit.x[2]),
        "lx": float(fit.x[3]),
        "ly": float(fit.x[4]),
        "rmse": float(np.sqrt(np.mean(errs ** 2))),
        "p95": float(np.percentile(errs, 95)),
        "max": float(np.max(errs)),
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--map-dir", required=True, type=Path, help="FAST-LIO-SAM run dir or RESULTS/KEY_FRAMES dir")
    ap.add_argument("--bag", required=True, type=Path, help="ROS 2 bag directory used to build the map")
    ap.add_argument("--output", required=True, type=Path, help="Output W2 map directory")
    ap.add_argument("--max-rmse", type=float, default=0.40, help="Max allowed NDT 2D rigid RMSE (m)")
    ap.add_argument("--max-holdout-p95", type=float, default=0.55, help="Max allowed holdout XY P95 (m)")
    ap.add_argument("--min-points", type=int, default=12, help="Minimum paired calibration keypoints")
    ap.add_argument("--max-points", type=int, default=50, help="Maximum keypoints written to config.yaml")
    ap.add_argument("--sample-step", type=float, default=2.0, help="Min spacing between config keypoints (m)")
    ap.add_argument("--force", action="store_true", help="Overwrite existing output directory only after validation passes")
    args = ap.parse_args()

    kf_dir = resolve_keyframes_dir(args.map_dir)
    pcd_src = kf_dir / "global.pcd"
    kf_pose_path = kf_dir / "keyframe_pose.txt"
    bag_dir = args.bag.resolve()
    out_dir = args.output.expanduser().resolve()

    if out_dir.exists() and not args.force:
        raise SystemExit(f"Output directory already exists: {out_dir} (pass --force to replace after validation)")

    # 1. Load optimized keyframes (converted to veh frame) and bag GNSS/IMU
    kf = load_keyframes_veh(kf_pose_path)
    gnss, imu = load_bag_gnss_and_imu(bag_dir)
    n_pcd_points = pcd_point_count(pcd_src)

    # 2. Time-range overlap & gap filtering (<= 0.5 s gap in both GNSS and IMU)
    t_lo = max(float(gnss[0, 0]), float(imu[0, 0]))
    t_hi = min(float(gnss[-1, 0]), float(imu[-1, 0]))
    kf_in = kf[(kf[:, 0] >= t_lo) & (kf[:, 0] <= t_hi)]
    if len(kf_in) < args.min_points:
        raise SystemExit(
            f"Too few keyframes overlapping bag GNSS/IMU time span: {len(kf_in)} < {args.min_points}"
        )

    keep = np.ones(len(kf_in), dtype=bool)
    for stamps in (gnss[:, 0], imu[:, 0]):
        idx = np.searchsorted(stamps, kf_in[:, 0]).clip(1, len(stamps) - 1)
        gaps = stamps[idx] - stamps[idx - 1]
        keep &= (gaps < 0.5)
    kf_sync = kf_in[keep]
    if len(kf_sync) < args.min_points:
        raise SystemExit(
            f"Too few keyframes after GNSS/IMU gap filtering (<0.5s): {len(kf_sync)} < {args.min_points}"
        )

    # Interpolate GNSS lat/lon/alt and IMU yaw at synchronized keyframe timestamps
    t_q = kf_sync[:, 0]
    lat_q = np.interp(t_q, gnss[:, 0], gnss[:, 1])
    lon_q = np.interp(t_q, gnss[:, 0], gnss[:, 2])
    alt_q = np.interp(t_q, gnss[:, 0], gnss[:, 3])
    imu_yaw_q = np.interp(t_q, imu[:, 0], np.unwrap(imu[:, 1]))

    map_xyz = kf_sync[:, 1:4]
    map_xy = map_xyz[:, :2]
    map_yaws = kf_sync[:, 4]

    # Geometry checks: total path length, spatial span, yaw span
    path_length = float(np.sum(np.linalg.norm(np.diff(map_xy, axis=0), axis=1)))
    spatial_span = float(np.linalg.norm(np.ptp(map_xy, axis=0)))
    yaw_span_rad = float(np.ptp(np.unwrap(map_yaws)))

    if spatial_span < 8.0 or yaw_span_rad < 0.5:
        raise SystemExit(
            f"Insufficient trajectory excitation: span={spatial_span:.2f}m (<8m) or yaw_span={math.degrees(yaw_span_rad):.1f}deg (<28.6deg)"
        )

    # Convert GNSS to local ENU relative to first synchronized keyframe (exact NDT formula)
    origin_lat = float(lat_q[0])
    origin_lon = float(lon_q[0])
    origin_alt = float(alt_q[0])
    north_scale = DEG2RAD * EARTH_RADIUS_M
    east_scale = north_scale * math.cos(origin_lat * DEG2RAD)
    enu_all = np.column_stack((
        (lon_q - origin_lon) * east_scale,
        (lat_q - origin_lat) * north_scale,
    ))

    # 3. Initial fit + robust outlier filtering (> max(1.0 m, 3.5 * MAD))
    ang0, orig0, rmse0, _, _, errs0 = ndt_2d_rigid_fit(enu_all, map_xy)
    med0 = float(np.median(errs0))
    mad0 = float(np.median(np.abs(errs0 - med0)))
    inlier_thresh = max(1.0, med0 + 4.0 * max(mad0, 0.05))
    inlier_mask = errs0 <= inlier_thresh
    n_outliers = int(np.sum(~inlier_mask))
    if int(np.sum(inlier_mask)) < args.min_points:
        raise SystemExit(f"Too few inliers after outlier rejection: {int(np.sum(inlier_mask))}")

    enu_in = enu_all[inlier_mask]
    map_xy_in = map_xy[inlier_mask]
    map_xyz_in = map_xyz[inlier_mask]
    map_yaws_in = map_yaws[inlier_mask]
    lat_in, lon_in, alt_in = lat_q[inlier_mask], lon_q[inlier_mask], alt_q[inlier_mask]

    # 4. Sample up to max_points evenly spaced keypoints for config.yaml
    selected_idx = [0]
    cum_dist = [0.0]
    for i in range(1, len(map_xy_in)):
        step = float(np.linalg.norm(map_xy_in[i] - map_xy_in[selected_idx[-1]]))
        if step >= args.sample_step:
            selected_idx.append(i)
            cum_dist.append(cum_dist[-1] + step)
    if selected_idx[-1] != len(map_xy_in) - 1:
        step = float(np.linalg.norm(map_xy_in[-1] - map_xy_in[selected_idx[-1]]))
        if step >= 0.5:
            selected_idx.append(len(map_xy_in) - 1)
            cum_dist.append(cum_dist[-1] + step)
    if len(selected_idx) > args.max_points:
        pick = np.linspace(0, len(selected_idx) - 1, args.max_points, dtype=int)
        selected_idx = [selected_idx[j] for j in pick]
        cum_dist = [cum_dist[j] for j in pick]

    if len(selected_idx) < args.min_points:
        raise SystemExit(f"Too few sampled keypoints for config.yaml: {len(selected_idx)} < {args.min_points}")

    enu_sel = enu_in[selected_idx]
    map_sel = map_xy_in[selected_idx]

    # 5. Exact NDT 2D rigid fit verification (BOTH centered and legacy first-point-origin) + holdout check
    ndt_yaw, ndt_orig, ndt_rmse, ndt_p95, ndt_max, _ = ndt_2d_rigid_fit(enu_sel, map_sel, centered=True)
    leg_yaw, leg_orig, leg_rmse, leg_p95, leg_max, _ = ndt_2d_rigid_fit(enu_sel, map_sel, centered=False)

    # Evaluate NDT transform fitted on selected keypoints against ALL inlier keyframes
    c, s = math.cos(ndt_yaw), math.sin(ndt_yaw)
    R2 = np.array([[c, -s], [s, c]], dtype=np.float64)
    all_errs = np.linalg.norm(enu_in @ R2.T + ndt_orig - map_xy_in, axis=1)
    all_rmse = float(np.sqrt(np.mean(all_errs ** 2)))
    all_p95 = float(np.percentile(all_errs, 95))

    # Independent holdout: fit on first 75% of inliers, test on last 25%
    split = max(args.min_points, int(len(enu_in) * 0.75))
    if len(enu_in) - split >= 5:
        h_yaw, h_orig, _, _, _, _ = ndt_2d_rigid_fit(enu_in[:split], map_xy_in[:split])
        hc, hs = math.cos(h_yaw), math.sin(h_yaw)
        Rh = np.array([[hc, -hs], [hs, hc]], dtype=np.float64)
        holdout_errs = np.linalg.norm(enu_in[split:] @ Rh.T + h_orig - map_xy_in[split:], axis=1)
        holdout_rmse = float(np.sqrt(np.mean(holdout_errs ** 2)))
        holdout_p95 = float(np.percentile(holdout_errs, 95))
    else:
        holdout_rmse, holdout_p95 = all_rmse, all_p95

    # Lever-arm 5-DOF diagnostic fit
    lever_diag = fit_lever_arm_diagnostic(enu_in, map_xy_in, map_yaws_in, ndt_yaw, ndt_orig)

    # Check yaw consistency against IMU ENU yaw
    imu_yaw_in = imu_yaw_q[inlier_mask]
    yaw_diff = np.angle(np.mean(np.exp(1j * (map_yaws_in - imu_yaw_in))))
    yaw_consistency_deg = math.degrees(abs(((ndt_yaw - yaw_diff + math.pi) % (2 * math.pi)) - math.pi))

    # Quality gate (checks BOTH centered and legacy first-waypoint-origin NDT formulas)
    failures = []
    if ndt_rmse > args.max_rmse:
        failures.append(f"NDT centered 2D rigid RMSE {ndt_rmse:.3f}m > {args.max_rmse:.3f}m")
    if leg_rmse > args.max_rmse:
        failures.append(f"NDT legacy first-origin 2D rigid RMSE {leg_rmse:.3f}m > {args.max_rmse:.3f}m")
    if holdout_p95 > args.max_holdout_p95:
        failures.append(f"Holdout XY P95 {holdout_p95:.3f}m > {args.max_holdout_p95:.3f}m")
    if yaw_consistency_deg > 15.0:
        failures.append(f"Yaw mismatch vs IMU ENU {yaw_consistency_deg:.1f}deg > 15.0deg (check coordinate flip)")

    gnss_points = []
    for k_i, (idx, dist_m) in enumerate(zip(selected_idx, cum_dist)):
        gnss_points.append({
            "index": int(k_i),
            "distance_m": round(float(dist_m), 3),
            "longitude": float(lon_in[idx]),
            "latitude": float(lat_in[idx]),
            "altitude": float(alt_in[idx]),
            "map_x": float(map_xyz_in[idx, 0]),
            "map_y": float(map_xyz_in[idx, 1]),
            "map_z": float(map_xyz_in[idx, 2]),
        })

    config_data = [{
        "name": "global.pcd",
        "longitude": origin_lon,
        "latitude": origin_lat,
        "altitude": origin_alt,
        "calibration_valid": len(failures) == 0,
        "gnss_points": gnss_points,
    }]

    pcd_sha = sha256_file(pcd_src)
    summary_lines = [
        "W2 FAST-LIO-SAM Map Calibration Summary",
        "=======================================",
        f"status: {'PASS' if not failures else 'FAIL'}",
        f"source_map_dir: {kf_dir}",
        f"source_bag: {bag_dir}",
        f"global_pcd_points: {n_pcd_points}",
        f"global_pcd_sha256: {pcd_sha}",
        f"total_keyframes: {len(kf)}",
        f"synced_keyframes: {len(kf_sync)} (outliers_removed={n_outliers})",
        f"config_keypoints: {len(gnss_points)}",
        f"trajectory_length_m: {path_length:.2f}",
        f"spatial_span_m: {spatial_span:.2f}",
        f"yaw_span_deg: {math.degrees(yaw_span_rad):.1f}",
        f"origin_lla: ({origin_lat:.9f}, {origin_lon:.9f}, {origin_alt:.3f})",
        f"ndt_centered_yaw_deg: {math.degrees(ndt_yaw):.2f}",
        f"ndt_centered_origin_xy_m: ({ndt_orig[0]:.3f}, {ndt_orig[1]:.3f})",
        f"ndt_centered_keypoints_rmse_m: {ndt_rmse:.3f} (p95={ndt_p95:.3f}, max={ndt_max:.3f})",
        f"ndt_legacy_first_origin_yaw_deg: {math.degrees(leg_yaw):.2f}",
        f"ndt_legacy_first_origin_rmse_m: {leg_rmse:.3f} (p95={leg_p95:.3f}, max={leg_max:.3f})",
        f"ndt_2d_rigid_all_inliers_rmse_m: {all_rmse:.3f} (p95={all_p95:.3f})",
        f"holdout_25pct_rmse_m: {holdout_rmse:.3f} (p95={holdout_p95:.3f})",
        f"lever_arm_5dof_rmse_m: {lever_diag['rmse']:.3f} (p95={lever_diag['p95']:.3f}, lx={lever_diag['lx']:.3f}m, ly={lever_diag['ly']:.3f}m, rank={lever_diag['rank']})",
        f"imu_yaw_consistency_err_deg: {yaw_consistency_deg:.2f}",
        f"imu_to_veh_extrinsic_m: ({T_IMU_TO_VEH[0]}, {T_IMU_TO_VEH[1]}, {T_IMU_TO_VEH[2]})",
    ]
    if failures:
        summary_lines.append("failures:")
        for f_msg in failures:
            summary_lines.append(f"  - {f_msg}")
    summary_text = "\n".join(summary_lines) + "\n"

    if failures:
        print(summary_text, file=sys.stderr)
        raise SystemExit("Calibration quality check FAILED; output directory was NOT created or overwritten.")

    # 6. Atomic staging into output directory (exactly 3 files)
    out_dir.parent.mkdir(parents=True, exist_ok=True)
    stage_dir = Path(tempfile.mkdtemp(prefix=f".{out_dir.name}.tmp.", dir=out_dir.parent))
    try:
        shutil.copy2(pcd_src, stage_dir / "global.pcd")
        with (stage_dir / "config.yaml").open("w") as f:
            yaml.safe_dump(config_data, f, sort_keys=False)
        (stage_dir / "calibration_summary.txt").write_text(summary_text)

        # Verify written YAML reloads cleanly
        check = yaml.safe_load((stage_dir / "config.yaml").read_text())
        assert isinstance(check, list) and len(check) == 1
        assert check[0]["name"] == "global.pcd" and check[0]["calibration_valid"] is True
        assert len(check[0]["gnss_points"]) == len(gnss_points)

        if out_dir.exists():
            backup = Path(tempfile.mkdtemp(prefix=f".{out_dir.name}.old.", dir=out_dir.parent))
            backup.rmdir()
            out_dir.rename(backup)
            try:
                stage_dir.rename(out_dir)
            except Exception:
                backup.rename(out_dir)
                raise
            shutil.rmtree(backup)
        else:
            stage_dir.rename(out_dir)
    except Exception:
        if stage_dir.exists():
            shutil.rmtree(stage_dir)
        raise

    print(summary_text)
    print(f"Exported W2 map successfully to: {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
