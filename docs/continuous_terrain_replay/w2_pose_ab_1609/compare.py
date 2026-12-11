"""Accumulate the recorded W2 static returns under two vehicle pose sources."""
import json
from pathlib import Path
import sqlite3
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.colors import Normalize
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
import yaml


OUT = Path(__file__).resolve().parent
FULL_BAG = Path('/home/shelter/data/bags/mapping_2026-12-09_1609')
SLICE_BAG = FULL_BAG.with_name(FULL_BAG.name + '_bumpy_48s')
GRID = .20
ROI = .80
SCAN_NS = 100_000_000
FAST_MATCH_NS = 20_000_000
W2 = '/static_point_ros'
GROUND = '/all_lidars_preprocessed_ground_ros'
LASER = '/rslidar_points_fairy'
BACKEND = '/aft_mapped_to_init'
LABELS = ('LeGO-LOAM', 'FAST-LIO2')
COLORS = ('#284c85', '#cc561a')


def bag_rows(directory, topics, lower=0, upper=2**63-1):
    for db in sorted(directory.glob('*.db3'), key=lambda p: int(p.stem.rsplit('_', 1)[1])):
        with sqlite3.connect(db.as_uri() + '?mode=ro', uri=True) as conn:
            binds = ','.join('?' * len(topics))
            yield from conn.execute(
                f'''SELECT t.name, m.data FROM messages m JOIN topics t ON t.id=m.topic_id
                    WHERE m.timestamp BETWEEN ? AND ? AND t.name IN ({binds}) ORDER BY m.timestamp''',
                (lower, upper, *topics),
            )


def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def micro(t):
    return t // 1000 * 1000


def xyz(v):
    return np.array([v.x, v.y, v.z])


def quat(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


def static_tf():
    result = {}
    for _, blob in bag_rows(SLICE_BAG, ('/tf_static',)):
        for msg in deserialize_message(blob, TFMessage).transforms:
            result[msg.header.frame_id, msg.child_frame_id] = (
                quat(msg.transform.rotation), xyz(msg.transform.translation))
    return result


def raw_scans():
    return np.array(sorted(stamp(deserialize_message(data, PointCloud2))
                          for _, data in bag_rows(SLICE_BAG, (LASER,))), dtype=np.int64)


def read_lego(frames):
    parent, parent_offset = frames['map', 'vmap']
    base, base_offset = frames['vveh', 'veh']
    rows = {}
    for _, data in bag_rows(SLICE_BAG, (BACKEND,)):
        msg = deserialize_message(data, Odometry)
        assert (msg.header.frame_id, msg.child_frame_id) == ('vmap', 'vveh')
        r = quat(msg.pose.pose.orientation)
        p = parent.apply(xyz(msg.pose.pose.position) + r.apply(base_offset)) + parent_offset
        rows[micro(stamp(msg))] = (p, (parent * r * base).as_quat())
    t = np.array(sorted(rows))
    return t, np.array([rows[k][0] for k in t]), Rotation.from_quat([rows[k][1] for k in t])


def match_fast(scans, fast_time):
    end = scans + SCAN_NS
    after = np.clip(np.searchsorted(end, fast_time), 0, len(end) - 1)
    before = np.maximum(0, after - 1)
    nearest = np.where(abs(end[after] - fast_time) < abs(end[before] - fast_time), after, before)
    delta = fast_time - end[nearest]
    valid = abs(delta) <= FAST_MATCH_NS
    assert len(set(nearest[valid])) == np.count_nonzero(valid), 'Ambiguous FAST-LIO2 scan IDs'
    return {micro(scans[r]): int(i) for i, r in zip(np.flatnonzero(valid), nearest[valid])}, delta[valid]


def read_xyz(msg):
    assert msg.header.frame_id == 'veh' and not msg.is_bigendian
    offsets = {field.name: field.offset for field in msg.fields}
    dtype = np.dtype({'names': list('xyz'), 'formats': ['<f4'] * 3,
                      'offsets': [offsets[k] for k in 'xyz'], 'itemsize': msg.point_step})
    a = np.ndarray((msg.height, msg.width), dtype, msg.data, strides=(msg.row_step, msg.point_step))
    p = np.column_stack([a[k].ravel() for k in 'xyz'])
    return p[np.isfinite(p).all(axis=1)]


def read_static_points(scan_ids):
    m = yaml.safe_load((SLICE_BAG / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    t0 = m['starting_time']['nanoseconds_since_epoch']
    t1 = t0 + m['duration']['nanoseconds']
    points, ground = {}, {}
    for name, data in bag_rows(FULL_BAG, (W2, GROUND), t0 - 1_000_000_000, t1 + 1_000_000_000):
        msg = deserialize_message(data, PointCloud2)
        key = stamp(msg)
        if key in scan_ids:
            target = points if name == W2 else ground
            assert key not in target
            target[key] = read_xyz(msg)
    return points, ground


def group_ground(points, candidates):
    # The recorded W2 merger prepends retained ground points to the static cloud.
    # Confirm the membership with the same-scan ground coordinates to 0.1 mm.
    limit = min(len(candidates), len(points))
    d, _ = cKDTree(candidates).query(points[:limit], distance_upper_bound=.0001)
    chosen = np.isfinite(d)
    assert not np.any(chosen[np.count_nonzero(chosen):]), 'Ground merge prefix is not contiguous'
    return points[:np.count_nonzero(chosen)]


def interpolate(times, poses, rots, ids):
    ref = (times - times[0]) * 1e-9
    query = (ids - times[0]) * 1e-9
    assert query.min() >= ref[0] and query.max() <= ref[-1]
    return np.column_stack([np.interp(query, ref, poses[:, k]) for k in range(3)]), Slerp(ref, rots)(query)


def poses_for(ids, t_lego, p_lego, r_lego, fast, idx, frames):
    lego_p, lego_r = interpolate(t_lego, p_lego, r_lego, ids)
    level = Rotation.from_matrix(fast['level_rotation'])
    fast_imu_rot = Rotation.from_quat(fast['quaternion'][idx])
    imu_in_veh_r, imu_in_veh_p = frames['veh', 'imu_link']
    veh_in_imu_p = imu_in_veh_r.inv().apply(-imu_in_veh_p)
    raw_fast_p = fast['position'][idx] + fast_imu_rot.apply(veh_in_imu_p)
    level_fast_r = level * fast_imu_rot * imu_in_veh_r.inv()
    level_fast_p = level.apply(raw_fast_p)
    # Align translation and heading once at the common stationary start. Preserve
    # roll/pitch and all subsequent motion estimated by each source.
    start_x = np.array([1., 0., 0.])
    a, b = lego_r[0].apply(start_x), level_fast_r[0].apply(start_x)
    yaw = np.arctan2(a[1], a[0]) - np.arctan2(b[1], b[0])
    align = Rotation.from_euler('z', yaw)
    return (lego_p - lego_p[0], align.apply(level_fast_p - level_fast_p[0])), (
        lego_r, align * level_fast_r), float(np.rad2deg(np.arctan2(np.sin(yaw), np.cos(yaw))))


def voxel_centroids(points):
    bins = np.floor(points / GRID).astype(np.int32)
    bins -= bins.min(axis=0)
    _, sy, sz = bins.max(axis=0).astype(np.int64) + 1
    key = (bins[:, 0].astype(np.int64) * sy + bins[:, 1]) * sz + bins[:, 2]
    del bins
    _, inverse, counts = np.unique(key, return_inverse=True, return_counts=True)
    return np.column_stack([np.bincount(inverse, points[:, k]) / counts for k in range(3)]).astype('<f4')


def write_pcd(path, p):
    with path.open('wb') as f:
        f.write(('VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                 f'WIDTH {len(p)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(p)}\nDATA binary\n').encode())
        p.astype('<f4', copy=False).tofile(f)


def cells(points, scan, path, phase=0., robust=True):
    # A single XY grid and a single corridor are applied to both pose sources.
    ij = np.floor((points[:, :2] - phase) / GRID).astype(np.int32)
    centers = (ij + .5) * GRID + phase
    keep = path.query(centers, distance_upper_bound=ROI)[0] < ROI
    ij, z, scan = ij[keep], points[keep, 2], scan[keep]
    order = np.lexsort((z, ij[:, 1], ij[:, 0]))
    ij, z, scan = ij[order], z[order], scan[order]
    starts = np.r_[0, np.flatnonzero(np.any(ij[1:] != ij[:-1], axis=1)) + 1]
    stops = np.r_[starts[1:], len(ij)]
    result = {}
    for s, e in zip(starts, stops):
        if robust:
            if e - s < 5 or len(set(scan[s:e])) < 3:
                continue
            width = np.diff(np.interp([.05 * (e-s-1), .95 * (e-s-1)], np.arange(e-s), z[s:e]))[0]
        else:
            if e - s < 2:
                continue
            width = z[e-1] - z[s]
        result[tuple(ij[s])] = float(width)
    return result


def summarize(left, right, shared=None):
    common = sorted(left.keys() & right.keys() if shared is None else shared)
    assert len(common) > 50, len(common)
    a, b = (np.array([source[k] for k in common]) for source in (left, right))
    counts = []
    for external in (left, right):
        counts.append(len(external))
    metrics = []
    for sample in (a,b):
        metrics.append({'median_cm': 100 * float(np.median(sample)),
                        'p95_cm': 100 * float(np.percentile(sample, 95)),
                        'cells_ge_20cm': int(np.count_nonzero(sample >= .20))})
    return {'eligible_cells': dict(zip(LABELS, counts)), 'common_cells': len(common),
            'same_cells': dict(zip(LABELS, metrics)),
            'fast_thinner_cells': int(np.count_nonzero(b < a)),
            'median_paired_delta_cm': 100 * float(np.median(b-a))}, np.array(common), a, b


def plot_chart(path, ground, full, results):
    font_file = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(font_file)
    font = font_manager.FontProperties(fname=font_file).get_name()
    plt.rcParams.update({'font.family':font, 'axes.unicode_minus':False,
                         'axes.spines.top':False, 'axes.spines.right':False})
    fig, ax = plt.subplots(2, 2, figsize=(10.8, 7.4), layout='constrained')
    fig.suptitle('同一批 W2 静态点，仅替换位姿来源', fontsize=17, fontweight='bold')
    for a, data, name in ((ax[0,0], ground, '保留下来的 W2 地面点'),
                          (ax[0,1], full, '走廊内全部 W2 静态点')):
        _, _, left, right = data
        for values, label_, color in zip((left, right), LABELS, COLORS):
            v = np.sort(values) * 100
            a.plot(v, np.arange(1, len(v)+1)/len(v)*100, label=label_, color=color, lw=2)
        a.set_xlim(0, 1.05 * max(np.percentile(np.r_[left, right], 99.5)*100, 20))
        a.axvline(20, color='#777777', linestyle=':', lw=1)
        a.set_title(name)
        a.set_xlabel('单格 Z 厚度（cm）')
        a.set_ylabel('共同网格的累计比例（%）')
        a.grid(alpha=.2)
        a.legend(frameon=False, loc='lower right')
    _, ij, a, b = ground
    delta = (b-a)*100
    bound = max(3., float(np.percentile(abs(delta), 97)))
    grid_xy = (ij+.5)*GRID
    panel = ax[1,0]
    panel.plot(path[:,0], path[:,1], color='#555555', lw=1.4, alpha=.8)
    img = panel.scatter(*grid_xy.T, c=delta, s=13, marker='s', cmap='RdBu_r',
                        norm=Normalize(-bound, bound), linewidths=0)
    panel.set_aspect('equal')
    panel.set_title('共同地面格厚度变化')
    panel.set(xlabel='X（m）', ylabel='Y（m）')
    fig.colorbar(img, ax=panel, label='FAST-LIO2 − LeGO-LOAM（cm）', shrink=.77)
    panel = ax[1,1]
    comparisons = [results[k]['same_cells'] for k in ('ground_all','ground_exact_backend','ground_shifted_grid')]
    xs = np.arange(len(comparisons))
    for i, (label_, color) in enumerate(zip(LABELS, COLORS)):
        bars = panel.bar(xs + (i-.5)*.33, [r[label_]['p95_cm'] for r in comparisons], .33,
                         color=color, label=label_)
        panel.bar_label(bars, fmt='%.1f', padding=2, fontsize=9)
    panel.set_xticks(xs, ['全部配对帧','后端同帧','平移网格'])
    panel.set_ylabel('地面格厚度 P95（cm）')
    panel.set_title('位姿配对与网格敏感性')
    panel.set_ylim(0, max(r[k]['p95_cm'] for r in comparisons for k in LABELS)*1.23)
    panel.grid(axis='y', alpha=.2)
    fig.savefig(OUT/'w2_pose_ab.png', dpi=170)
    plt.close(fig)


def main():
    trial = Path(sys.argv[1]) if len(sys.argv) > 1 else OUT
    fast = np.load(trial/'fast_poses.npz')
    capture = json.loads((trial/'capture.json').read_text())
    frames = static_tf()
    raw = raw_scans()
    ids = {micro(t) for t in raw}
    t_lego, p_lego, r_lego = read_lego(frames)
    fast_matches, offsets = match_fast(raw, fast['stamp_ns'])
    points, ground = read_static_points(ids)
    matched = np.array(sorted(points.keys() & ground.keys() & fast_matches.keys()), dtype=np.int64)
    matched = matched[(matched >= t_lego[0]) & (matched <= t_lego[-1])]
    index = [fast_matches[t] for t in matched]
    exact = np.isin(matched, t_lego)
    assert len(matched) >= 400 and sum(exact) >= 100
    pos, rot, yaw = poses_for(matched, t_lego, p_lego, r_lego, fast, index, frames)
    times = (matched - matched[0]) * 1e-9
    print(f'{len(raw)} raw, {len(points)} W2, {len(matched)} shared, {sum(exact)} exact backend', flush=True)
    print(f'First anchor yaw adjustment {yaw:.4f} degrees; times {times[-1]:.3f} s', flush=True)

    static_series = [points[t] for t in matched]
    ground_series = [group_ground(points[t],ground[t]) for t in matched]
    frame_ids = np.repeat(np.arange(len(matched), dtype=np.int32), [len(a) for a in ground_series])
    assert len(frame_ids) >= 100_000
    common_path = (pos[0] + pos[1]) * .5
    path_tree = cKDTree(common_path[:, :2])
    all_ground_cells, exact_ground_cells, shifted_cells, full_cells, maps = [], [], [], [], []
    transformed_ground = []
    for i, pose_name in enumerate(LABELS):
        gm = np.concatenate([(rot[i][j].apply(p) + pos[i][j]).astype('f4')
                             for j, p in enumerate(ground_series)])
        transformed_ground.append(gm)
        all_ground_cells.append(cells(gm, frame_ids, path_tree))
        exact_mask = exact[frame_ids]
        exact_ground_cells.append(cells(gm[exact_mask], frame_ids[exact_mask], path_tree))
        shifted_cells.append(cells(gm, frame_ids, path_tree, phase=.10))

        cloud = np.concatenate([(rot[i][j].apply(p) + pos[i][j]).astype('f4')
                                for j, p in enumerate(static_series)])
        voxel = voxel_centroids(cloud)
        del cloud
        name = ('lego_w2_static.pcd', 'fastlio2_w2_static.pcd')[i]
        write_pcd(OUT/name, voxel)
        maps.append({'file':name,'voxel_centroids':len(voxel)})
        full_cells.append(cells(voxel, np.zeros(len(voxel), dtype=np.int32), path_tree, robust=False))
        print(f'{pose_name}: {len(voxel):,} map voxels, {len(all_ground_cells[i]):,} eligible ground cells', flush=True)

    exact_ids = matched[exact]
    trimmed = (matched >= exact_ids[0]) & (matched <= exact_ids[-1])
    trimmed_indices = np.flatnonzero(trimmed)
    trimmed_frame_ids = frame_ids[trimmed[frame_ids]]
    low_rate_p, low_rate_r = interpolate(exact_ids, pos[1][exact], rot[1][exact], matched[trimmed])
    low_rate_ground = np.concatenate([
        (low_rate_r[k].apply(ground_series[j]) + low_rate_p[k]).astype('f4')
        for k, j in enumerate(trimmed_indices)
    ])
    trimmed_cells = [cells(gm[trimmed[frame_ids]], trimmed_frame_ids, path_tree)
                     for gm in transformed_ground]
    low_rate_cells = cells(low_rate_ground, trimmed_frame_ids, path_tree)
    cadence_common = trimmed_cells[0].keys() & trimmed_cells[1].keys() & low_rate_cells.keys()
    cadence = summarize(*trimmed_cells, shared=cadence_common)[0]
    cadence['same_cells']['FAST-LIO2 resampled'] = summarize(
        trimmed_cells[0], low_rate_cells, shared=cadence_common
    )[0]['same_cells']['FAST-LIO2']
    cadence['shared_frames'] = len(trimmed_indices)
    cadence['fast_resampled_pose_anchors'] = len(exact_ids)

    ground_report = summarize(*all_ground_cells)
    exact_report = summarize(*exact_ground_cells)
    shifted_report = summarize(*shifted_cells)
    full_report = summarize(*full_cells)
    results = {k: r[0] for k,r in (
        ('ground_all', ground_report), ('ground_exact_backend', exact_report),
        ('ground_shifted_grid', shifted_report), ('full_voxel_corridor', full_report))}
    results['ground_equal_pose_cadence'] = cadence
    report = {
        'bags': {'pose_slice':str(SLICE_BAG),'w2_static_full':str(FULL_BAG)},
        'fast_replay':capture,
        'pairing': {
            'raw_clouds':len(raw),'w2_static_in_slice':len(points),'ground_in_slice':len(ground),
            'lego_backend_poses':len(t_lego),'fast_matched_to_scan':len(fast_matches),
            'shared_frames':len(matched),'backend_exact_shared_frames':int(sum(exact)),
            'common_scans_from_slice_start_s':((matched[[0,-1]] - raw[0])*1e-9).tolist(),
            'fast_end_time_minus_nominal_ms_min_median_max':(np.percentile(offsets,[0,50,100])*1e-6).tolist(),
            'static_input_points_each':sum(map(len, static_series)),
            'ground_input_points_each':sum(map(len, ground_series)),
        },
        'transform': {
            'lego':'recorded map <- vmap, backend vmap <- vveh, recorded vveh <- veh',
            'fast':'static IMU gravity correction, original FAST IMU pose, recorded imu_link <- veh',
            'fast_heading_adjustment_deg':yaw,
            'translation':'each vehicle position sampled at the same first stationary scan is the origin; no later fit',
            'timing':'W2 and backend paired by scan identity; backend header follows the first point but mapping uses features corrected to the scan end; FAST publication uses scan end stamp. Match FAST to raw start + 0.1s within 20ms. Linear XYZ and angular SLERP for non-backend frames.',
        },
        'metric': {'grid_m':GRID,'common_corridor_radius_m':ROI,
                   'corridor':'mean XY path of the two aligned sources',
                   'ground':'same-scan W2 ground labels intersected with static cloud by position <=0.1 mm; per-cell P95–P05 before voxelization with at least 5 points from at least 3 scans, metric reported on cells valid in both maps',
                   'full':'accumulate identical points, take XYZ centroid per 0.2m 3D voxel, compare max-min Z in joint XY cells with at least 2 voxel centroids',
                   'shifted_grid':'repeat ground metric with XY grid shifted 0.1m in both directions',
                   'equal_pose_cadence':'retain only FAST poses from exact backend scans, then interpolate to the same static scans with the same method as LeGO; compare all three on common ground cells'}, 
        'trajectory': {k:{'xy_length_m':float(np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1).sum()),
                          'relative_end_z_cm':100*float(p[-1,2])}
                       for k,p in zip(LABELS,pos)},
        'maps':dict(zip(LABELS,maps)),
        'results':results,
    }
    (OUT/'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    plot_chart(common_path, ground_report, full_report, results)
    print(json.dumps(results, ensure_ascii=False, indent=2), flush=True)


if __name__ == '__main__':
    main()
