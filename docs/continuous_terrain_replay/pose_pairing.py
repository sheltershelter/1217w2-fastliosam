"""Audit recorded LiDAR, preprocess and NDT header stamps without replaying a vehicle."""
import argparse
from bisect import bisect_left
from collections import Counter
import json
from pathlib import Path

import numpy as np

from phase0 import NDT, RAW, SCAN, RecordedBag


def nearest(stamps, stamp):
    i = bisect_left(stamps, stamp)
    return min(stamps[max(0, i - 1):i + 1], key=lambda t: abs(t - stamp), default=None)


def audit(bag):
    raw, cloud, poses = (bag.by_header_stamp(topic) for topic in (RAW, SCAN, NDT))
    if not all((raw, cloud, poses)):
        raise ValueError("Raw, preprocessed and NDT pose topics must all be recorded")
    pose_stamps = sorted(poses)
    # Retain only pose stamps without an exact known input. An adjacent scan's
    # valid pose cannot be counted as a shifted result for an unmatched input.
    raw_keys = {ns // 1000 * 1000 for ns in raw} | set(raw)
    unowned_poses = [ns for ns in pose_stamps if ns not in raw_keys and ns not in cloud]
    # Canonicalize the raw stamps the same way as the runtime PCL publisher.
    inside_span_count = sum(pose_stamps[0] <= ns // 1000 * 1000 <= pose_stamps[-1] for ns in raw)
    counts = Counter()
    delays_ms, misses = [], []
    exact_inside_span = 0
    for ns in sorted(raw):
        normalized = ns // 1000 * 1000
        pose = poses.get(normalized) or poses.get(ns)
        processed = cloud.get(normalized) or cloud.get(ns)
        if pose:
            counts["exact_pose"] += 1
            exact_inside_span += pose_stamps[0] <= normalized <= pose_stamps[-1]
            if processed:
                delays_ms.append((pose[0] - processed[0]) / 1e6)
            continue
        candidate = nearest(unowned_poses, normalized)
        offset = candidate - normalized if candidate is not None else None
        if offset is not None and abs(offset) <= 2000:
            reason = "unclaimed_pose_within_2_us"
        elif offset is not None and abs(offset) <= 10_000_000:
            reason = "unclaimed_pose_shift_candidate_2_us_to_10_ms"
        elif processed:
            reason = "preprocessed_recorded_pose_missing"
        else:
            reason = "preprocessed_and_pose_missing"
        counts[reason] += 1
        misses.append({"raw_stamp_ns": ns, "reason": reason, "unclaimed_pose_offset_ns": offset,
                       "position_in_pose_span": ("before" if normalized < pose_stamps[0] else
                                                 "after" if normalized > pose_stamps[-1] else "inside")})
    logs = Counter()
    log_windows = {window: Counter() for window in ("before", "inside", "after")}
    first_pose_receive, last_pose_receive = min(row[0] for row in poses.values()), max(row[0] for row in poses.values())
    for row in bag.rows("/rosout"):
        entry = bag.read(row)
        message = entry.msg
        if "NDT rejected scan:" in message:
            kind = message.partition("NDT rejected scan: ")[2].partition(" (")[0]
        elif "pointsCurrentCallback Now" in message:
            kind = "NDT callback start"
        elif "Waiting for RViz 2D Pose Estimate" in message:
            kind = "NDT waiting for initial pose"
        else:
            continue
        window = "before" if row[0] < first_pose_receive else "after" if row[0] > last_pose_receive else "inside"
        logs[kind] += 1
        log_windows[window][kind] += 1
    return {
        "raw_unique_stamps": len(raw), "preprocessed_unique_stamps": len(cloud),
        "pose_unique_stamps": len(poses), "counts": dict(counts),
        "exact_pose_fraction": counts["exact_pose"] / len(raw),
        "misses_by_pose_span": dict(Counter(row["position_in_pose_span"] for row in misses)),
        "within_pose_span": {"exact": exact_inside_span, "raw": inside_span_count,
                             "exact_fraction": exact_inside_span / inside_span_count if inside_span_count else None},
        "pose_latency_after_preprocess_receive_ms": {
            "p50": float(np.percentile(delays_ms, 50)), "p95": float(np.percentile(delays_ms, 95)),
            "over_100ms": sum(delay > 100 for delay in delays_ms), "samples": len(delays_ms)
        } if delays_ms else None,
        "ndt_rosout_counts_not_per_scan_attribution": dict(logs),
        "ndt_rosout_by_pose_receive_window": log_windows,
        "unmatched_frames": misses,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    report = {}
    for directory in args.bags:
        bag = RecordedBag(directory)
        try:
            result = audit(bag)
            report[directory.name] = result
        finally:
            bag.close()
        print(directory.name, result["counts"], result["ndt_rosout_counts_not_per_scan_attribution"], flush=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
