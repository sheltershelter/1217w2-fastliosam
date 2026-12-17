"""Read-only W2 ground sampling audit. Pre-filter only, not a clearance test."""
import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np
from trace_returns import Bag, Buffer, Duration, ns, pose, TransformException


def project(msg, rot, pos):
    assert msg.header.frame_id == 'veh' and not msg.is_bigendian
    assert [(f.name, f.offset) for f in msg.fields[:3]] == [('x', 0), ('y', 4), ('z', 8)]
    xyz = np.frombuffer(msg.data, '<f4').reshape(-1, msg.point_step // 4)[:, :3]
    x, y, z = xyz.T
    xyz = xyz[(x >= -3) & (x <= 8) & (abs(y) <= 2.5) & (abs(z) <= 3)]
    ranges = np.linalg.norm(xyz[:, :2], axis=1)
    height = rot.apply(xyz)[:, 2] + pos[2]
    xyz[:, 2] = -.1225
    xy = np.floor((rot.apply(xyz) + pos)[:, :2] / .30).astype(np.int64)
    assert np.all(abs(xy[:, 1]) < 49999)  # unique integer key in this map
    return xy[:, 0] * 100000 + xy[:, 1], height, ranges


def audit(path):
    bag = Bag(path)
    tf = Buffer(cache_time=Duration(seconds=300))
    for topic, put in [('/tf_static', tf.set_transform_static), ('/tf', tf.set_transform)]:
        for _, m in bag.read(topic):
            for tr in m.transforms:
                put(tr, 'bag')
    nonground = '/all_lidars_preprocessed_without_ground_ros'
    hits = bag.read(nonground) if nonground in bag.topics else None
    stamps, nearest, counts, gaps = [], [], Counter(), []
    last_hit, prev = {}, {}
    eligible, near, turn, rear = Counter(), 0, 0, 0
    echoes = {}
    if '20261211_1608' in path.stem:
        events = json.loads(Path(__file__).with_name('returns.json').read_text())['events']
        echoes = {e['sec']: e['points_veh_xyzi'] for e in events}
    echo_cells, front_seen = set(), 0
    for _, m in bag.read('/all_lidars_preprocessed_ground_ros'):
        st = ns(m.header.stamp)
        if hits is not None:
            _, obstacles = next(hits)
            assert ns(obstacles.header.stamp) == st
        try:
            rot, pos = pose(tf, st)
        except TransformException:
            continue
        stamps.append(st)
        keys, z, ranges = project(m, rot, pos)
        if len(keys):
            nearest.append(float(ranges.min()))
            near += int(ranges.min() < 2.5)
        cells, inv, n = np.unique(keys, return_inverse=True, return_counts=True)
        counts.update(n.tolist())
        if hits is None:
            continue
        occ = np.unique(project(obstacles, rot, pos)[0])
        last_hit.update(dict.fromkeys(occ, st))
        blocked = set((occ[:, None] + [100000*i+j for i in (-1,0,1) for j in (-1,0,1)]).ravel())
        low, high = np.full(len(n), np.inf), np.full(len(n), -np.inf)
        np.minimum.at(low, inv, z)
        np.maximum.at(high, inv, z)
        # Audit the recorded echoes, never remove them from the input.
        if bag.rel(st) in echoes:
            xyz = np.array(echoes[bag.rel(st)])[:, :3]
            xyz[:, 2] = -.1225
            xy = np.floor((rot.apply(xyz) + pos)[:, :2] / .30).astype(np.int64)
            echo_cells.update((xy[:, 0] * 100000 + xy[:, 1]).tolist())
        if bag.rel(st) >= 148.87:
            front_seen += int(bool(echo_cells.intersection(cells)))
            turn += 1
            rear += int(6000002 in cells)
        for k, num in zip(cells[high-low <= .06], n[high-low <= .06]):
            if k in blocked or k not in last_hit:
                continue
            eligible[int(num)] += 1
            if k in prev and prev[k] > last_hit[k]:
                gaps.append((st-prev[k])*1e-6)
            prev[k] = st

    def quantiles(a):
        return np.round(np.percentile(a, [10, 50, 90, 95]), 3).tolist() if len(a) else []
    def histogram(c):
        return [c[1], c[2], sum(c.values())-c[1]-c[2]]
    result = dict(frames_with_tf=len(stamps), scan_ms=quantiles(np.diff(stamps)*1e-6),
                  closest_m=quantiles(nearest), frames_inside_2_5m=near, points_per_cell=histogram(counts))
    if nonground in bag.topics:
        result.update(after_hit_points=histogram(eligible), after_hit_gap_ms=quantiles(gaps),
                      gaps_over_150ms=sum(g > 150 for g in gaps),
                      gap_count=len(gaps), turn_frames=turn, rear_60_2_seen=rear)
    if echoes:
        result.update(left_front_world_cells=[divmod(k, 100000) for k in sorted(echo_cells)],
                      turn_frames_with_ground_in_echo_cells=front_seen)
    return result


if __name__ == '__main__':
    print(json.dumps({Path(p).stem: audit(Path(p)) for p in sys.argv[1:]}, indent=2))
