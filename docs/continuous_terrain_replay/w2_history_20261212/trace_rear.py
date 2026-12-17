"""Read-only 16:08 rear-cell attribution. Run next to cable_counterfactual.json."""
import json
from collections import defaultdict
from pathlib import Path

import numpy as np
from rclpy.duration import Duration
from tf2_ros import Buffer

from trace_returns import pose
from compare_turn_sweeps import Bag, covered_world_cells, ns

HERE = Path(__file__).resolve().parent
RES, GROUND_Z = .30, -.1225


def xyz(msg):
    assert msg.header.frame_id == 'veh' and not msg.is_bigendian
    assert [(f.name, f.offset) for f in msg.fields[:3]] == [('x', 0), ('y', 4), ('z', 8)]
    p = np.frombuffer(msg.data, '<f4').reshape(-1, msg.point_step // 4)[:, :3]
    return p[np.isfinite(p).all(axis=1)].astype(float)


def collect(bag, tf, needed):
    history = defaultdict(list)
    for suffix in ['_without_ground', '']:
        for _, msg in bag.read('/all_lidars_preprocessed' + suffix + '_ros', bag.start + 133 * 10**9):
            stamp = ns(msg.header.stamp)
            sec = bag.rel(stamp)
            rot, pos = pose(tf, stamp)
            p = xyz(msg)
            x, y, z = p.T
            if suffix:
                p = p[(x >= -.8) & (x <= 8) & (abs(y) <= 2.5) & (abs(z) <= 3)]
                xy = p[:, :2]
            else:
                # Height range uses the entire local map, including behind x = -0.8.
                p = p[(abs(x) < 15) & (abs(y) < 15)]
                cells, reverse = np.unique(np.floor(p[:, :2] / RES), axis=0, return_inverse=True)
                xy = (cells + .5) * RES
            projected = rot.apply(np.c_[xy, np.full(len(xy), GROUND_Z)]) + pos
            world = np.floor(projected[:, :2] / RES).astype(int)
            for key in needed:
                hits = np.flatnonzero((world[:, 0] == key[0]) & (world[:, 1] == key[1]))
                for idx in ([hits] if suffix and hits.size else hits):
                    points = p[idx] if suffix else p[reverse.reshape(-1) == idx]
                    if not suffix and np.ptp(points[:, 2]) < .15 - 1e-6:
                        continue
                    history[key].append(dict(sec=sec, world=key,
                        kind='non_ground' if suffix else 'height_range', count=len(points),
                        mean_xy_veh=points[:, :2].mean(0).round(4).tolist(),
                        above_ground_m=(np.array([points[:, 2].min(),points[:, 2].max()])-GROUND_Z).round(4).tolist()))
    return history


def audit():
    original = json.loads((HERE.parent / 'w2_alignment_20261211/turn_sweep/turn_sweep_comparison.json').read_text())
    replay = json.loads((HERE / 'cable_counterfactual.json').read_text())
    bag = Bag(Path(original['bag']))
    tf = Buffer(cache_time=Duration(seconds=300))
    for topic in ['/tf_static', '/tf']:
        for _, msg in bag.read(topic):
            for tr in msg.transforms:
                (tf.set_transform_static if topic == '/tf_static' else tf.set_transform)(tr, 'bag')
    grids = {bag.rel(ns(g.header.stamp)): ns(g.header.stamp)
             for _, g in bag.read('/grid_cost_map/local_occupancy_grid_map', bag.start + 148 * 10**9)}
    frames = [f for n in ['14', '15'] for f in replay['segments'][n]['remaining_unknown']]
    rear = frames[0]['baseline']
    assert len(frames) == 109 and len(rear) == 9 and all(c < 50 for r, c in rear)
    areas = {}
    for f in frames:
        t = f['sec']
        rot, pos = pose(tf, grids[t])
        for r, c in rear:
            _, keys = covered_world_cells(rot.as_matrix(), pos, (c - 49.5)*RES, (r - 49.5)*RES, RES)
            areas[t, r, c] = keys
    history = collect(bag, tf, {k for keys in areas.values() for k in keys})
    # The 12 omitted points are at 147.57 and 149.07 s. Verify no late events
    # (including the omitted points) entered any of the rear world cells.
    assert all(e['sec'] < 147.57 for events in history.values() for e in events)
    first, timeline = [], []
    for f in frames:
        t = f['sec']
        predicted = []
        for r, c in rear:
            hits = [e for k in areas[t,r,c] for e in history[k] if t-15 <= e['sec'] <= t]
            if hits:
                predicted.append([r,c])
                if f is frames[0]:
                    first.append(dict(center_veh_m=[round((c-49.5)*RES,2), round((r-49.5)*RES,2)],
                                      latest=max(hits, key=lambda e:e['sec'])))
        assert predicted == f['baseline'], (t, predicted, f['baseline'])
        if not timeline or timeline[-1]['unknown'] != len(predicted):
            timeline.append(dict(sec=t, unknown=len(predicted)))
    return dict(model='15 s non-ground and height-range veto, baseline without 12 points',
                checked=len(areas), unknown=sum(len(f['baseline']) for f in frames),
                timeline=timeline, first_frame=first)


if __name__ == '__main__':
    print(json.dumps(audit(), indent=2))
