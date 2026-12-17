"""Replay the same C++ diagnostics on the recorded maps and optional paired variants."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/'w2_alignment_20261211'))
from compare_turn_sweeps import Bag, closest_past, ns, wrap, yaw


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('executable')
    parser.add_argument('--grids', type=Path)
    args = parser.parse_args()
    info=json.loads((HERE.parent/'w2_alignment_20261211/turn_sweep/turn_sweep_comparison.json').read_text())
    b=Bag(Path(info['bag']))
    tf=Buffer(cache_time=Duration(seconds=300))
    odom=[]
    for topic in ('/tf_static','/tf'):
        for rx,msg in b.read(topic):
            for tr in msg.transforms:
                (tf.set_transform_static if topic=='/tf_static' else tf.set_transform)(tr,'bag')
                if (tr.header.frame_id,tr.child_frame_id)==('odom','veh'):
                    odom.append((rx,ns(tr.header.stamp)))

    def pose(st):
        tr=tf.lookup_transform('map','veh',Time(nanoseconds=st)).transform
        return tr.translation.x,tr.translation.y,yaw(tr.rotation)

    turns={f['grid_stamp_sec']:(key,math.radians(turn['target_heading_deg']))
           for key,turn in info['turns'].items() for f in turn['frames']}
    extra=np.load(args.grids) if args.grids else None
    labels=extra['labels'].tolist() if extra else ['recorded']
    seq=[]
    inputs=[]
    for rx,g in b.read('/grid_cost_map/local_occupancy_grid_map',b.start+148*10**9):
        st=ns(g.header.stamp)
        sec=b.rel(st)
        if sec not in turns:
            continue
        key,target=turns[sec]
        gx,gy,angle=pose(st)
        px,py,body=pose(closest_past(odom,rx))
        c,s=math.cos(angle),math.sin(angle)
        x,y=c*(px-gx)+s*(py-gy),-s*(px-gx)+c*(py-gy)
        origin=g.info.origin.position
        assert g.info.height==g.info.width==100
        raw=np.array(g.data).reshape(100,100)
        arrays=[raw]
        if extra:
            assert extra['times'][len(seq)]==sec
            arrays=extra['grids'][len(seq)]
            assert np.array_equal(raw,arrays[0])
        seq.append(dict(sec=sec,goal=key,offset_m=[x,y]))
        geom=[x,y,wrap(body-angle),wrap(target-body),origin.x,origin.y,g.info.resolution]
        for a in arrays:
            inputs.append(' '.join(map(str,geom))+' '+' '.join(map(str,a.ravel().tolist())))
    assert len(seq)==109
    data=subprocess.run([args.executable],input='\n'.join(inputs)+'\n',text=True,capture_output=True,check=True)
    rows=np.array([line.split() for line in data.stdout.splitlines()],int).reshape(109,len(labels),5)
    summary={}
    for key in ['14','15']:
        subset=rows[[f['goal']==key for f in seq]]
        assert len(subset)==(41 if key=='14' else 68)
        summary[key]=dict(frames=len(subset),clear=dict(zip(labels,subset.sum(axis=0).tolist())))
    for f,r in zip(seq,rows):
        f['clear']=dict(zip(labels,r.tolist()))
    print(json.dumps(dict(columns=['full_905','center_300','body_4x300','w2_guarded','w2_guarded_050'],summary=summary,frames=seq),indent=1))


if __name__=='__main__':
    main()
