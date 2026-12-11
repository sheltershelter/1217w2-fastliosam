"""Summarize and plot the replay using the saved frame and trajectory traces."""
import argparse
import csv
import gzip
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager, pyplot as plt
import numpy as np

from closed_replay import DT, integrate

MODES = ("fixed", "speed", "swept")
MODE_LABELS = {"fixed": "固定框", "speed": "速度延长", "swept": "延长＋扫掠"}
COLORS = {"fixed": "#8d6150", "speed": "#228276", "swept": "#244fa1"}


def read_results(directory):
    results = {}
    for file in sorted(directory.glob("*.json.gz")):
        with gzip.open(file, "rt") as stream:
            result = json.load(stream)
        results[result["scene"], result["mode"]] = result
    return results


def closed(result):
    return [r for r in result["trace"] if r["phase"] == "closed"]


def offset(row):
    return round(row["offset_m"], 3) if row["offset_m"] is not None else None


def assert_feedback(rows):
    max_error = 0.0
    for row, following in zip(rows, rows[1:]):
        assert row["scan_receive_ns"] <= row["ns"]
        assert following["ns"] - row["ns"] == round(DT * 1e9)
        cmd = row["actuation"]
        v, w = (0., 0.) if cmd["brake"] else (cmd["v"], cmd["w"])
        pose = integrate(row["pose"], v, w, DT)
        max_error = max(max_error, float(np.max(np.abs(pose - following["pose"]))))
        assert abs(v - following["v"]) < 1e-7 and abs(w - following["w"]) < 1e-7
    if max_error > 1e-8:
        raise ValueError(f"Invalid feedback trace, largest one-step error {max_error}")
    return max_error


def physical_gap_on_reference(reference, scored_world):
    if reference is None or not scored_world:
        return None
    from closed_replay import rectangle_clearance
    points = np.asarray(scored_world)
    return min(rectangle_clearance(points, np.asarray(r["pose"])) for r in closed(reference))


def first_plan_difference(rows, baseline):
    if baseline is None:
        return None
    ref = {r["ns"]: r for r in closed(baseline) if r["plan"]}
    for row in rows:
        match = ref.get(row["ns"])
        if not row["plan"] or match is None:
            continue
        a, b = offset(row), offset(match)
        if ((a is None) != (b is None)) or (a is not None and abs(a - b) >= 0.20):
            return dict(t_s=row["t_s"], time=row["time"], offset_m=a, baseline_offset_m=b,
                        pose_difference_m=float(np.linalg.norm(np.asarray(row["pose"][:2]) - match["pose"][:2])))
    return None


def summarize(results, output):
    table = []
    for (scene, mode), result in results.items():
        rows = closed(result)
        assert rows
        position_error = assert_feedback(rows)
        plans = [r for r in rows if r["plan"]]
        marked = [r for r in plans if (r["marking"]["target_marked_points"]
                                     if r["marking"]["target_marked_points"] is not None
                                     else r["marking"]["marked_points"]) > 0]
        switches = [r for r in plans if offset(r) is not None and abs(offset(r)) >= .20]
        stopped = [r for r in rows if r["control"]["brake"]]
        clearance = [r for r in rows if r["clearance_m"] is not None]
        least = min(clearance, key=lambda r: r["clearance_m"]) if clearance else None
        fixed = results.get((scene, "fixed"))
        ref = results.get((scene.split("_")[0] + "_clear", "swept")) if scene.startswith(("left_", "right_")) else None
        pair_difference = first_plan_difference(rows, fixed)
        t = lambda matches: matches[0]["t_s"] if matches else None
        timeline = lambda matches: matches[0]["time"] if matches else None
        table.append(dict(
            scene=scene, mode=mode, plan_frames=len(plans), closed_ticks=len(rows),
            end=result["finish_reason"], end_time=result["geometry"].get("support_exit", {}).get("time", rows[-1]["time"]),
            first_detection_s=t(marked), first_detection_time=timeline(marked), detection_frames=len(marked),
            first_noncentral_candidate_s=t(switches), first_noncentral_candidate_time=timeline(switches),
            first_candidate_difference_s=pair_difference["t_s"] if pair_difference else None,
            first_candidate_difference_time=pair_difference["time"] if pair_difference else None,
            signed_candidate_m=pair_difference["offset_m"] if pair_difference else None,
            fixed_candidate_m=pair_difference["baseline_offset_m"] if pair_difference else None,
            pose_difference_at_first_candidate_m=pair_difference["pose_difference_m"] if pair_difference else None,
            first_brake_s=t(stopped), first_brake_time=timeline(stopped), brake_ticks=len(stopped),
            brake_command_duration_s=round(len(stopped) * DT, 6),
            minimum_clearance_m=least["clearance_m"] if least else None,
            minimum_clearance_s=least["t_s"] if least else None,
            clear_reference_clearance_m=physical_gap_on_reference(ref, result["geometry"]["scoring_points"]),
            max_feedback_error=position_error,
        ))
    with (output / "closed_metrics.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(table[0]))
        writer.writeheader()
        writer.writerows(table)
    (output / "closed_metrics.json").write_text(json.dumps(table, indent=2, ensure_ascii=False) + "\n")
    return table


def plot(results, summary, open_summary, path):
    families = {font.name for font in font_manager.fontManager.ttflist}
    for family in ("Noto Sans CJK SC", "Noto Sans CJK JP"):
        if family in families:
            plt.rcParams["font.family"] = family
            break
    plt.rcParams["axes.unicode_minus"] = False
    fig, axes = plt.subplots(3, 2, figsize=(12.5, 10.7), layout="constrained")
    fig.suptitle("SCOUT MINI 前方障碍层离线回放", fontsize=18, fontweight="bold")
    open_scene = open_summary["scenes"]["bollard"]
    origin = open_scene["speed"]["first"]["receive_ns"]
    histogram = axes[0, 0]
    for n, mode in enumerate(MODES):
        record = open_scene[mode]
        delay = (record["first"]["receive_ns"] - origin) / 1e9
        histogram.hlines(n, 0, delay, color=COLORS[mode], lw=3)
        histogram.scatter(delay, n, color=COLORS[mode], s=42)
        histogram.text(delay + .03, n, f'{record["first"]["time"]}  ·  {record["frames"]} 帧',
                       color=COLORS[mode], va="center")
    histogram.set(xlim=(-.06, 1.28), ylim=(-.5, 2.5), yticks=np.arange(3),
                  yticklabels=[MODE_LABELS[m] for m in MODES], xlabel="相对首次识别（秒）",
                  title="石墩 · 原录包开环")
    histogram.invert_yaxis()

    ax = axes[0, 1]
    for mode in ("fixed", "swept", "speed"):
        plans = [r for r in closed(results["bollard", mode]) if r["plan"]]
        x = [r["t_s"] for r in plans]
        y = [r["offset_m"] if r["offset_m"] is not None else np.nan for r in plans]
        ax.step(x, y, where="post", label=MODE_LABELS[mode], color=COLORS[mode],
                lw=2.2 if mode == "swept" else 1.6, ls="--" if mode == "speed" else "-")
    ax.axvline(.1, color=COLORS["speed"], ls=":", lw=1)
    ax.set(xlabel="自 13:59:21.300 起（秒）", ylabel="候选路线偏移（米）",
           title="石墩 · 短窗口闭环换轨")
    ax.legend(loc="lower right", fontsize=9)

    for ax, scene, title in zip(axes[1], ("left_inner", "right_inner"), ("左转 · 内侧柱", "右转 · 内侧柱")):
        for mode in ("fixed", "swept", "speed"):
            rows = closed(results[scene, mode])
            ax.plot([r["t_s"] for r in rows], [r["clearance_m"] for r in rows],
                    label=MODE_LABELS[mode], color=COLORS[mode], ls="--" if mode == "speed" else "-",
                    lw=2.3 if mode == "swept" else 1.5)
        ax.axhline(0, color="#555555", lw=1)
        ax.set(xlim=(0, 3.7), ylim=(-.15, 1.5), xlabel="闭环时间（秒）",
               ylabel="车身到点簇的净空（米）", title=title)
        ax.legend(fontsize=9)
        ax.axhspan(-.15, 0, color="#f4e6e0", zorder=0)

    index = {(r["scene"], r["mode"]): r for r in summary}
    for ax, direction, title in zip(axes[2], ("left", "right"), ("左转 · 侧方静态柱", "右转 · 侧方静态柱")):
        group = [f"{direction}_side", f"{direction}_far"]
        x = np.arange(len(group))
        for i, mode in enumerate(MODES):
            values = [index[scene, mode]["detection_frames"] for scene in group]
            bars = ax.bar(x + (i - 1) * .22, values, .19, color=COLORS[mode], label=MODE_LABELS[mode])
            ax.bar_label(bars, padding=2, fontsize=9)
        ax.set(ylim=(0, 15), xticks=x, xticklabels=["近侧", "远侧"], ylabel="标记帧（共 51 帧）", title=title)
        ax.legend(fontsize=9, loc="upper right")

    for ax in axes.ravel():
        ax.spines[["right", "top"]].set_visible(False)
        ax.grid(axis="y", alpha=.18)
    fig.savefig(path, dpi=160, facecolor="white")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", type=Path)
    parser.add_argument("--figure", type=Path)
    args = parser.parse_args()
    results = read_results(args.results)
    summary = summarize(results, args.results)
    if args.figure:
        open_summary = json.loads((args.results / "open_summary.json").read_text())
        plot(results, summary, open_summary, args.figure)


if __name__ == "__main__":
    main()
