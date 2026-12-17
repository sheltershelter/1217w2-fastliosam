"""Trace the left-front echoes and independently check the paired replay's five key cells."""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformException
from rclpy.time import Time
from rclpy.duration import Duration

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'w2_alignment_20261211'))
from compare_turn_sweeps import Bag, ns


def pose(tf, stamp):
    t = tf.lookup_transform('map','veh',Time(nanoseconds=stamp)).transform
    q, p = t.rotation, t.translation
    return Rotation.from_quat([q.x,q.y,q.z,q.w]), np.array([p.x,p.y,p.z])


def audit(bag, paired):
    tf = Buffer(cache_time=Duration(seconds=300))
    for _,m in bag.read('/tf_static'):
        for tr in m.transforms:
            tf.set_transform_static(tr,'bag')
    for _,m in bag.read('/tf'):
        for tr in m.transforms:
            tf.set_transform(tr,'bag')
    # Diagnostic selection in lidar azimuth. Never used to mask live data.
    signatures, events, history = [], [], []
    for _,m in bag.read('/all_lidars_preprocessed_without_ground_ros'):
        assert m.header.frame_id=='veh' and not m.is_bigendian
        assert [(f.name,f.offset) for f in m.fields[:4]]==[('x',0),('y',4),('z',8),('intensity',16)]
        stamp = ns(m.header.stamp)
        sec = bag.rel(stamp)
        try:
            rot, pos = pose(tf,stamp)
        except TransformException:
            continue
        p = np.frombuffer(m.data,'<f4').reshape(-1,m.point_step//4)[:,[0,1,2,4]]
        x,y,z,intensity = p.T
        az = np.degrees(np.arctan2(y,x+.003))
        sel = (np.hypot(x+.003,y)<1.05)&(z>.28)&(z<.55)&(az>=40)&(az<55)
        if 4<=sel.sum()<=12 and 96<=np.median(intensity[sel])<=110:
            signatures.append([sec,*pos[:2]])
            if sec>=140:
                events.append(dict(sec=sec, points_veh_xyzi=p[sel].round(6).astype(float).tolist(),
                    az_deg=[float(az[sel].min()),float(az[sel].max())],
                    nominal_above_ground_m=[float(z[sel].min()+.1225),float(z[sel].max()+.1225)],
                    map_center=(rot.apply(p[sel,:3])+pos).mean(0).tolist()))
        if sec < 133:
            continue
        roi = (x>=-.8)&(x<=8)&(np.abs(y)<=2.5)&(np.abs(z)<=3)
        xyz = p[roi,:3].copy()
        xyz[:,2] = -.1225
        projected = rot.apply(xyz)+pos
        # Generous spatial crop around the final stationary vehicle.
        hit = np.linalg.norm(projected[:,:2]-[17.45,1.52],axis=1)<2.5
        if hit.any():
            history.append((sec, projected[hit]))
    stamps = {bag.rel(ns(m.header.stamp)):ns(m.header.stamp)
              for _,m in bag.read('/grid_cost_map/local_occupancy_grid_map',bag.start+148*10**9)}
    checks=[]
    for row in paired['frames'][-109:]:
        sec = row['sec']
        rot, pos = pose(tf,stamps[sec])
        world = np.vstack([a for t,a in history if sec-15<=t<=sec])
        # Invert the ground-plane projection to obtain vehicle XY on this frame.
        basis = rot.as_matrix()
        local = (world[:,:2]-pos[:2]+.1225*basis[:2,2]) @ np.linalg.inv(basis[:2,:2]).T
        for index,(c,r) in enumerate(paired['keys']):
            if row['baseline']['keys'][index]>=0 or row['review']['keys'][index]<0:
                continue
            center = np.array([c-49.5,r-49.5])*.30
            distance = np.linalg.norm(np.maximum(np.abs(local-center)-.15,0.),axis=1)
            checks.append([sec,index,float(distance.min())])
    sig = np.array(signatures)
    return dict(signature_frames=len(sig),vehicle_map_y_m=[sig[:,2].min(),sig[:,2].max()],
                events=events,restored_key_cell_frames=len(checks),
                min_projected_distance_m=min(c[-1] for c in checks),
                changes_within_10cm=sum(c[-1]<=.10 for c in checks))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('bag',type=Path)
    parser.add_argument('paired',type=Path)
    args=parser.parse_args()
    print(json.dumps(audit(Bag(args.bag),json.loads(args.paired.read_text())),indent=2))
