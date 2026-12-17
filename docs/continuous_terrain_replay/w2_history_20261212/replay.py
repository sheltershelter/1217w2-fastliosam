"""Paired grid_cost_map replay. No vehicle, controller or planner publishers."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer
from rclpy.time import Time
from rclpy.duration import Duration

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent/'w2_alignment_20261211'))
from compare_turn_sweeps import Bag, ns

TOPICS = ['/all_lidars_preprocessed_ground_ros','/all_lidars_preprocessed_without_ground_ros',
          '/all_lidars_preprocessed_ros']
KEYS = [(51,50),(51,51),(52,50),(52,51),(51,52)]
NAMES = ('baseline','review')


def global_cloud():
    xyz = np.loadtxt(next((ROOT/'src/map/2026-11-26_134714_online').glob('*.pcd')),
                     skiprows=11, dtype='<f4')
    m = PointCloud2()
    m.header.frame_id = 'map'
    m.width, m.height = len(xyz), 1
    m.fields = [PointField(name=name, offset=i*4, datatype=7, count=1)
                for i,name in enumerate(['x','y','z','intensity'])]
    m.point_step, m.row_step = 16, 16*m.width
    m.data = xyz.tobytes()
    return m


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('binary',type=Path)
    parser.add_argument('bag',type=Path)
    parser.add_argument('out',type=Path)
    parser.add_argument('--motion',action='store_true',help='Also replay the dynamic memory candidate')
    parser.add_argument('--save-turn-grids',action='store_true',help='Save final 109 grids for alignment diagnostics')
    parser.add_argument('--previous-motion',type=Path,help='Compare installed and revised dynamic recovery directly')
    parser.add_argument('--full-history',action='store_true',help='16:08 bag, all 1441 TF-aligned scans')
    args = parser.parse_args()
    names = (*NAMES, 'motion') if args.motion else NAMES
    if args.previous_motion:
        args.motion = True
        names = ('previous','motion')
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or os.getenv('ROS_DOMAIN_ID') != '196':
        raise RuntimeError('Use localhost only, domain 196')
    args.out.mkdir(exist_ok=True,parents=True)
    bag = Bag(args.bag)
    tf = Buffer(cache_time=Duration(seconds=300))
    for _,m in bag.read('/tf_static'):
        for t in m.transforms:
            tf.set_transform_static(t,'bag')
    for _,m in bag.read('/tf'):
        for t in m.transforms:
            tf.set_transform(t,'bag')
    source = (ROOT/'src/common/config/scout_mini_continuous_trial.yaml').read_text()
    # Pin both switches per node even if the W2 profile enables them by default.
    source = source.replace('    enable_dynamic_obstacle_memory: true', '    enable_dynamic_obstacle_memory: false')
    rclpy.init()
    node = rclpy.create_node('offline_history_replay')
    prefix = '/history_'+str(os.getpid())
    mp = node.create_publisher(PointCloud2,prefix+'/map',
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    clock = node.create_publisher(Clock,prefix+'/clock',10)
    tp = node.create_publisher(TFMessage,prefix+'/tf',10)
    pubs = [node.create_publisher(PointCloud2,prefix+t,8) for t in TOPICS]
    ready, received = {}, {k:{} for k in names}
    procs,logs = [],[]
    tmp = tempfile.TemporaryDirectory()
    def wait_until(predicate, duration=5):
        end = time.monotonic()+duration
        while not predicate():
            if time.monotonic()>end or any(p.poll() is not None for p in procs):
                raise RuntimeError(f'replay timeout, check logs in {args.out}')
            rclpy.spin_once(node, timeout_sec=.005)
    try:
        for name in names:
            node.create_subscription(OccupancyGrid,prefix+'/'+name+'/global',
                lambda m,k=name: ready.update({k:m}),10)
            node.create_subscription(OccupancyGrid,prefix+'/'+name+'/local',
                lambda m,k=name: received[k].update({ns(m.header.stamp):m}),10)
            cfg = Path(tmp.name)/(name+'.yaml')
            cfg.write_text(source.replace('/grid_cost_map:', '/history_'+name+':', 1))
            binary = args.previous_motion if name == 'previous' else args.binary
            cmd = [str(binary),'--ros-args','--params-file',str(cfg),
                   '-r','__node:=history_'+name,'-p','use_sim_time:=true',
                   '-p','enable_temporal_obstacle_review:='+('true' if name!='baseline' else 'false')]
            if name in ('previous','motion'):
                cmd.extend(['-p','enable_dynamic_obstacle_memory:=true','--log-level','history_'+name+':=debug'])
            remap = {t:t for t in TOPICS+['/tf','/tf_static','/clock','/rslidar_points_fairy']}
            remap['/global_laser_cloud_map']='/map'
            for key in ['global','local']:
                remap['/grid_cost_map/'+key+'_occupancy_grid_map']='/'+name+'/'+key
                remap['/grid_cost_map/'+key+'_grid_map']='/'+name+'/'+key+'_layers'
            for src,dest in remap.items():
                cmd.extend(['-r',src+':='+prefix+dest])
            logs.append((args.out/(name+'.log')).open('w'))
            procs.append(subprocess.Popen(cmd,stdout=logs[-1],stderr=subprocess.STDOUT))
        wait_until(lambda: all(p.get_subscription_count()>=len(names) for p in pubs+[clock,tp,mp]), 12)
        clock.publish(Clock(clock=Time(nanoseconds=bag.start).to_msg()))
        mp.publish(global_cloud())
        wait_until(lambda:len(ready)==len(names),12)
        assert ready[names[0]].data and all(ready[k].data == ready[names[0]].data for k in names)
        _,recorded=next(bag.read('/grid_cost_map/global_occupancy_grid_map'))
        print('Global cost disagreements vs bag:',np.sum(np.array(ready[names[0]].data)!=np.array(recorded.data)))
        start=bag.start if args.full_history else bag.start+130*10**9
        streams=[bag.read(topic,start) for topic in TOPICS+['/grid_cost_map/local_occupancy_grid_map']]
        if args.full_history:
            next(streams[-1])  # recorded local map begins one scan before the clouds
        frames=[]
        turn_grids=[]
        for batch in zip(*streams,strict=True):
            ground,non_ground,combined,original=[msg for _,msg in batch]
            st=ns(combined.header.stamp)
            assert all(ns(m.header.stamp)==st for _,m in batch)
            if args.full_history and not tf.can_transform('map','veh',Time(nanoseconds=st)):
                continue
            tr=tf.lookup_transform('map','veh',Time(nanoseconds=st))
            tr.header.stamp=combined.header.stamp
            clock.publish(Clock(clock=combined.header.stamp))
            tp.publish(TFMessage(transforms=[tr]))
            pubs[0].publish(ground)
            pubs[1].publish(non_ground)
            time.sleep(.010)
            # Allow best-effort TF and clock subscribers on all isolated nodes to catch up.
            if args.motion:
                if args.previous_motion:
                    clock.publish(Clock(clock=combined.header.stamp))
                tp.publish(TFMessage(transforms=[tr]))
                time.sleep(.015 if args.previous_motion else (.035 if args.save_turn_grids else .005))
            pubs[2].publish(combined)
            # If either node is still waiting for its transform, repeat the
            # *same* clock/TF, never the scan. Do not change vehicle timeouts.
            retry_at = time.monotonic() + .025
            def have_grids():
                nonlocal retry_at
                if all(st in received[k] for k in names):
                    return True
                if args.previous_motion and time.monotonic() >= retry_at:
                    tp.publish(TFMessage(transforms=[tr]))
                    clock.publish(Clock(clock=combined.header.stamp))
                    retry_at = time.monotonic() + .020
                return False
            wait_until(have_grids,2)
            grids=[original]+[received[k].pop(st) for k in names]
            assert all(m.info.width==m.info.height==100 for m in grids)
            arrays=[np.asarray(m.data).reshape(100,100) for m in grids]
            if args.save_turn_grids and bag.rel(st)>=148.87:
                turn_grids.append(np.stack(arrays))
            old,new=arrays[1:3]
            diff=new!=old
            if args.previous_motion:
                if not np.array_equal(new[old>50],old[old>50]):
                    print('high-cost mismatch',bag.rel(st),np.argwhere((old>50)&diff))
                assert np.array_equal(new[old>50],old[old>50]), 'measured cost changed'
            assert np.all((old[diff]<0)&(new[diff]>=0)&(new[diff]<=50)), 'Unexpected cost change'
            y,x=np.indices(old.shape)
            if args.previous_motion:
                # A valid recovery only changes the projected history ROI. A
                # whole-map difference indicates unequal input readiness.
                roi=((x-49.5)*.3>=-1.2)&((x-49.5)*.3<=5)&(abs((y-49.5)*.3)<=2)
                assert not np.any(diff & ~roi), ('out-of-ROI change',bag.rel(st),int(diff.sum()))
            disk=np.hypot(np.maximum(abs((x-49.5)*.3)-.15,0),
                          np.maximum(abs((y-49.5)*.3)-.15,0))<=.905
            assert disk.sum()==44
            rec={'sec':bag.rel(st),'changes':int(diff.sum()),'changed_disk':int((diff&disk).sum())}
            for label,a in zip(('recorded',*names),arrays):
                rec[label]=dict(unknown=int(((a<0)&disk).sum()),high=int(((a>50)&disk).sum()),
                                keys=[int(a[r,c]) for c,r in KEYS])
            if args.previous_motion:
                rec['motion_diff']=dict(hard=int((old>=99).sum()),high=int((old>50).sum()),
                    restored=int(diff.sum()),held=0,
                    rear_right=[int(new[r,47]) for r in (47,48,49)])
            elif args.motion:
                trial=arrays[-1]
                if np.any((new>=99)&(trial<99)):
                    print('hard regression',bag.rel(st),np.argwhere((new>=99)&(trial<99)),trial[(new>=99)&(trial<99)])
                assert np.all(trial[new>=99]>=99), 'hard protection lost'
                assert np.all(trial[old>=99]>=99), 'baseline hard protection lost'
                rec['motion_diff']=dict(hard=int((new>=99).sum()),
                    restored=int(((new<0)&(trial>=0)&(trial<=50)).sum()),
                    held=int(((new>=0)&(new<=50)&(trial<0)).sum()),
                    rear_right=[int(trial[r,47]) for r in (47,48,49)])
            frames.append(rec)
        assert len(frames)==(1441 if args.full_history else 299)
        if args.save_turn_grids:
            assert len(turn_grids)==109
            np.savez_compressed(args.out/'turn_grids.npz', grids=np.stack(turn_grids),
                times=[f['sec'] for f in frames[-109:]], labels=['recorded',*names])
        report={'keys':KEYS,'frames':frames,'summary':{}}
        for goal,lo,hi in [(14,148.87,152.96),(15,152.96,160)]:
            sub=[f for f in frames if lo<=f['sec']<hi]
            assert len(sub)==(41 if goal==14 else 68)
            summary={'frames':len(sub)}
            for label in ('recorded',*names):
                rows=[f[label] for f in sub]
                summary[label]=dict(unknown_median=float(np.median([r['unknown'] for r in rows])),
                    clear=sum(r['unknown']==r['high']==0 for r in rows),
                    key_unknown_frames=(np.array([r['keys'] for r in rows])<0).sum(0).tolist())
            report['summary'][goal]=summary
        if args.motion:
            import re
            logs[-1].flush()
            counts = re.findall(r'Obstacle memory pending=(\d+) moving=(\d+) released_dynamic=(\d+) released_reobserved=(\d+)',
                                (args.out/'motion.log').read_text())
            assert len(counts)==len(frames), len(counts)
            for f,c in zip(frames,counts):
                f['motion_diff'].update(zip(('pending','moving','early','reobserved'),map(int,c)))
            report['motion_metrics']={k:sum(f['motion_diff'][k] for f in frames)
                for k in ('hard','restored','held','moving','early','reobserved')}
            if args.previous_motion:
                for label in names:
                    rows = re.findall(r'released_dynamic=(\d+) released_reobserved=(\d+)(?: sparse=(\d+))?',
                                      (args.out/(label+'.log')).read_text())
                    assert len(rows)==len(frames)
                    report[label+'_totals'] = [sum(int(n or 0) for n in a) for a in zip(*rows)]
                    print(label,report[label+'_totals'])
            print(report['motion_metrics'])
            from motion_check import verify
            report['synthetic'] = verify(bag.end+200*10**9,clock,tp,pubs,received,wait_until)
            print(report['synthetic'])
        print(json.dumps(report['summary'],indent=2))
        (args.out/'paired.json').write_text(json.dumps(report,indent=1)+'\n')
    finally:
        for p in procs:
            p.terminate()
            p.wait(timeout=5)
        for log in logs:
            log.close()
        tmp.cleanup()
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
