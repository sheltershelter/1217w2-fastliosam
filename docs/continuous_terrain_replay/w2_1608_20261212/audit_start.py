"""Audit a recorded start area. No ROS publishers, PCD edits or map exports."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt, label
from tf2_ros import TransformException

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'w2_alignment_20261211'))
from compare_turn_sweeps import Bag, ns, Time, Buffer, Duration, Rotation


def fit_floor(xyz):
    """Robust local plane, returning a prediction at (0,0) only for review."""
    if len(xyz) < 12:
        return None
    x, y, z = xyz.T
    design = np.column_stack([x, y, np.ones(len(z))])
    use = abs(z - np.median(z)) <= .09
    for _ in range(4):
        if use.sum() < .80 * len(xyz):
            return None
        coeff, _, rank, _ = np.linalg.lstsq(design[use], z[use], rcond=None)
        if rank < 3 or np.linalg.norm(coeff[:2]) > np.tan(np.deg2rad(12)):
            return None
        residual = z - design @ coeff
        use = abs(residual) <= .045
    if use.sum() < .80 * len(xyz) or np.ptp(z[use]) > .18:
        return None
    if any(np.count_nonzero(use & (x*i > 0) & (y*j > 0)) < 2
           for i in [-1, 1] for j in [-1, 1]):
        return None
    return dict(z_m=round(float(coeff[2]), 4), inliers=int(use.sum()),
                outliers=int((~use).sum()), span_m=round(float(np.ptp(z)), 4))


def observations(bag, origin, r, cells, shape):
    tf = Buffer(cache_time=Duration(seconds=300))
    for topic in ['/tf_static', '/tf']:
        for _, msg in bag.read(topic):
            for v in msg.transforms:
                if topic == '/tf':
                    tf.set_transform(v, 'bag')
                else:
                    tf.set_transform_static(v, 'bag')
    hits = defaultdict(list)
    wanted = np.zeros(shape, bool)
    for cell in cells:
        wanted[cell] = True
    missing_tf = 0
    for topic in ['ground', 'without_ground']:
        for rx, m in bag.read('/all_lidars_preprocessed_'+topic+'_ros'):
            assert m.header.frame_id == 'veh' and not m.is_bigendian
            assert [(f.name,f.offset,f.datatype) for f in m.fields[:3]] == [
                ('x',0,7), ('y',4,7), ('z',8,7)]
            assert m.row_step == m.width*m.point_step
            st = ns(m.header.stamp)
            try:
                t = tf.lookup_transform('map', 'veh', Time(nanoseconds=st)).transform
            except TransformException:
                missing_tf += 1
                continue
            q, p = t.rotation, t.translation
            points = np.frombuffer(m.data, '<f4').reshape(-1, m.point_step//4)[:, :3]
            points = points[np.isfinite(points).all(axis=1)]
            x,y,z = (Rotation.from_quat([q.x,q.y,q.z,q.w]).apply(points)+[p.x,p.y,p.z]).T
            cols = np.floor((x-origin.x)/r).astype(int)
            rows = np.floor((y-origin.y)/r).astype(int)
            inside = (cols>=0)&(cols<shape[1])&(rows>=0)&(rows<shape[0])
            idx = np.flatnonzero(inside)
            idx = idx[wanted[rows[idx],cols[idx]]]
            groups = defaultdict(list)
            for k in idx:
                groups[rows[k],cols[k]].append(z[k])
            for cell, heights in groups.items():
                hits[cell,topic].append((st, bag.rel(rx), float(np.median(heights))))
    return hits, missing_tf


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('pcd', type=Path, help='11.26 ASCII map, fields x y z intensity')
    parser.add_argument('--start', type=float, nargs=2, default=(17.045,-31.720))
    args = parser.parse_args()
    bag = Bag(args.bag)
    _, grid = next(bag.read('/grid_cost_map/global_occupancy_grid_map'))
    assert grid.header.frame_id == 'map' and abs(grid.info.origin.orientation.w-1)<1e-6
    a = np.asarray(grid.data).reshape(grid.info.height, grid.info.width)
    o, r = grid.info.origin.position, grid.info.resolution
    def cell(x,y):
        return (int(np.floor((y-o.y)/r)), int(np.floor((x-o.x)/r)))
    start = cell(*args.start)
    _, goal = next(bag.read('/move_base_simple/goal'))
    assert goal.header.frame_id == 'map'
    target = cell(goal.pose.position.x,goal.pose.position.y)
    rows, cols = np.indices(a.shape)
    radius = np.hypot(rows-start[0],cols-start[1])*r
    unknown = a < 0
    scenarios = []
    for extent in [0,.65,.8,1.,1.5]:
        # Counterfactual connectivity only. Never alter the recorded costs.
        hypothetical = unknown & (radius<=extent)
        distance = distance_transform_edt((~unknown | hypothetical) & (a<99))*r
        ids,_ = label(distance>=.65)
        group = ids[start]
        scenarios.append(dict(radius_m=extent, assumed_cells=int(hypothetical.sum()),
            clearance_m=round(float(distance[start]),4),
            component_size=int((ids==group).sum()) if group else 0,
            connected_to_first_goal=bool(group and group==ids[target])))
    cells = list(zip(*np.where(unknown & (radius<=1.5))))
    hits, missing_tf = observations(bag, o, r, cells, a.shape)
    with args.pcd.open() as f:
        for line in f:
            if line.startswith('FIELDS'):
                assert line.split()[1:4]==['x','y','z']
            if line.startswith('DATA'):
                assert line.strip()=='DATA ascii'
                break
        x,y,z = np.loadtxt(f, usecols=(0,1,2)).T
    ground = np.full(a.shape, np.inf)
    u,v = np.floor((x-o.x)/r).astype(int),np.floor((y-o.y)/r).astype(int)
    valid = (u>=0)&(u<a.shape[1])&(v>=0)&(v<a.shape[0])
    np.minimum.at(ground, (v[valid],u[valid]), z[valid])
    records = []
    for row,col in cells:
        near = (np.hypot(rows-row,cols-col)*r<=.800001)&np.isfinite(ground)&(a>=0)&(a<99)
        xyz = np.column_stack([(cols[near]-col)*r,(rows[near]-row)*r,ground[near]])
        plane = fit_floor(xyz)
        def series(kind):
            samples = hits[(row,col),kind]
            if not samples:
                return dict(frames=0)
            return dict(frames=len(set(s[0] for s in samples)),
                        rx_s=[round(samples[0][1],3),round(samples[-1][1],3)],
                        z_median_m=round(float(np.median([s[2] for s in samples])),4))
        low, high = series('ground'), series('without_ground')
        if high['frames']:
            status = 'non_ground_veto'
        elif plane is None or low['frames']<3 or abs(low['z_median_m']-plane['z_m'])>.045:
            status = 'insufficient_support'
        else:
            status = 'review_only'
        records.append(dict(x=round(o.x+(col+.5)*r,3), y=round(o.y+(row+.5)*r,3),
            inside_clearance=bool(radius[row,col]<.65), plane=plane,
            ground=low, non_ground=high, decision=status))
    print(json.dumps(dict(bag=args.bag.name, start=args.start, missed_tf_messages=missing_tf,
        hypothetical_four_connected=scenarios, rescan=records), indent=2))


if __name__ == '__main__':
    main()
