"""Read real unreleased vetoes and pair their source geometry with scan-time TF."""
import csv, sys, sqlite3, pickle
from pathlib import Path
from collections import defaultdict
import numpy as np
from scipy.spatial.transform import Rotation
from split import ns, messages, PointCloud2, deserialize_message

tmp = Path(sys.argv[1])
old = Path.home()/'bags_tmp/w2_align_20261211_1608/w2_align_20261211_1608_0.db3'

def clouds(name):
    if name == 'main':
        counts = {int(t):int(n) for t,n,g in csv.reader((tmp/'split.csv').open())}
        for m in messages('/all_lidars_preprocessed_ros'):
            if ns(m) in counts:
                yield ns(m), m, counts[ns(m)]
    else:
        with sqlite3.connect(old.as_uri()+'?mode=ro', uri=True) as db:
            query = """select data from messages where topic_id=(select id from topics where
                       name='/all_lidars_preprocessed_without_ground_ros') order by timestamp"""
            for blob, in db.execute(query):
                m = deserialize_message(blob,PointCloud2)
                yield ns(m), m, m.width

def eligible(t, a):
    i,j,center,blocked,hard,last,confirmed,bad,departed = a
    return (not center and t-blocked >= 15*10**9 and hard > 0 and
            last == blocked and confirmed > 0 and not bad)

def extract(name):
    pose, hard, veto, prior = {}, defaultdict(list), defaultdict(list), {}
    resets = []
    for typ,stamp,*a in csv.reader((tmp/(name+'.csv')).open()):
        t = int(stamp)
        if typ == 'R':
            resets.append(t)
        if typ == 'E':
            assert a == ['0']
        if typ == 'T':
            q = np.array(a[1:],float)
            pose[t] = (Rotation.from_quat(q[3:]).as_matrix(), q[:3], int(a[0]))
        if typ == 'H':
            hard[t].append((tuple(map(int,a[:2])),np.array(a[2:],float)))
        if typ == 'V':
            cell = (t,int(a[1]),int(a[0]))
            prior[cell] = float(a[2])
            veto[cell].append(tuple(map(int,a[3:])))
    assert len(pose) == (636 if name=='main' else 1441)
    assert len(resets)<=1 and (not resets or resets[0]<=list(pose)[2])
    cand = {c:(prior[c],vs) for c,vs in veto.items() if all(eligible(c[0],a) for a in vs)}
    keys = sorted({v[:2] for _,vs in cand.values() for v in vs})
    assert keys and all(0 <= cost <= .50 for cost,_ in cand.values())
    all_obs = defaultdict(list)
    hard_support = defaultdict(list)
    frame_ids = {t:i for i,t in enumerate(pose)}
    rays = {}
    for t,m,n in clouds(name):
        if t not in pose:continue
        assert m.header.frame_id=='veh' and m.height==1
        R,o,trusted=pose[t]
        raw=np.frombuffer(m.data,'<f4').reshape(-1,m.point_step//4)[:n,:3]
        p=raw[np.isfinite(raw).all(axis=1)].astype(float)
        # The Fairy in both recordings uses the same translation, no extrinsic rotation.
        # Only use real, non-ground returns to avoid aiming rays at voxel centroids.
        rays[t]=p[(p[:,0]<0)&(np.abs(p[:,2])<=3)].astype('f')
        if resets and t<resets[0]:continue
        p=p[(p[:,0]>=-3)&(p[:,0]<=8)&(abs(p[:,1])<=2.5)&(abs(p[:,2])<=3)]
        projected=p[:,:2]@R[:2,:2].T + o[:2] - .1225*R[:2,2]
        ij=np.floor(projected/.30).astype(int)
        for key in keys:
            select=(ij[:,0]==key[0]) & (ij[:,1]==key[1])
            # Include the entire local source cell for each hard hit, not just
            # returns falling into the world key containing the source center.
            for k,center in hard[t]:
                if k!=key: continue
                support=np.all(abs(p[:,:2]-center)<=.150001,axis=1)
                hard_support[key].append((t, int(support.sum())))
                select |= support
            if select.any():
                points=p[select]
                xyz=points@R.T+o
                all_obs[key].append(np.c_[xyz, projected[select],points[:,2]+.1225,
                                          np.full(len(xyz),frame_ids[t])])
    assert list(rays)==list(pose)
    print(name,len(veto),len(cand),len(keys))
    for key in keys:
        print(key,sum(len(a) for a in all_obs[key]),len(hard_support[key]),
              min((n for _,n in hard_support[key]),default=-1))
    with (tmp/(name+'.pkl')).open('wb') as f:
        pickle.dump((pose,cand,all_obs,hard_support,rays,len(veto)),f,protocol=5)

if __name__=='__main__':
    for name in sys.argv[2:]:extract(name)
