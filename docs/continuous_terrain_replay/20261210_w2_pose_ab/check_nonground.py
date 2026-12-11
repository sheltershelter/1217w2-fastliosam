"""Check repeated non-ground W2 returns around the same rough corridors."""
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree

from compare_w2 import HISTORY, LABELS, OUT, RUNS, shared_poses


def local_voxels(points,size):
    ij=np.floor(points/size).astype(np.int64)+(1<<17)
    assert ij.min()>=0 and ij.max()<(1<<18)
    key=(ij[:,0]*(1<<18)+ij[:,1])*(1<<18)+ij[:,2]
    _,inv,c=np.unique(key,return_inverse=True,return_counts=True)
    return np.column_stack([np.bincount(inv,points[:,k])/c for k in range(3)])


def pass_clouds(cloud,index,fi,pos,rot,elapsed,pivot,corridor,path):
    selected=[[],[]]
    path_dist=corridor.query(path[:,:2],distance_upper_bound=17.)[0]
    for i,j in enumerate(fi):
        if path_dist[i]>17.:
            continue
        start,n=index[j,1:3]
        kept_ground=index[j,4]
        points=cloud[start+kept_ground:start+n]
        r2=np.sum(points[:,:2]**2,axis=1)
        mask=(r2<=12.**2)&(points[:,2]>=.10)&(points[:,2]<=2.)
        if not np.any(mask):
            continue
        p=rot[i].apply(points[mask])+pos[i]
        within=corridor.query(p[:,:2],distance_upper_bound=4.)[0]<4.
        if np.any(within):
            selected[int(elapsed[i]>=pivot)].append(p[within].astype('f4',copy=False))
    return [local_voxels(np.concatenate(seq),.12) for seq in selected]


def cell_id(xy,phase,size):
    p=np.floor((xy-phase)/size).astype(np.int64)+(1<<17)
    return p[:,0]*(1<<18)+p[:,1]


def measure(clouds,phase):
    packed=[[cell_id(p[:,:2],phase,1.) for p in seq] for seq in clouds]
    supported=[]
    for seq in packed:
        for k in seq:
            u,n=np.unique(k,return_counts=True)
            supported.append(set(u[n>=6]))
    common=set.intersection(*supported)
    assert len(common)>5
    result={'common_1m_cells':len(common)}
    for label,seq,keys in zip(LABELS,clouds,packed):
        a,b=[p[np.isin(key,list(common))] for p,key in zip(seq,keys)]
        ab=cKDTree(b).query(a)[0]
        ba=cKDTree(a).query(b)[0]
        distances=np.r_[ab,ba]*100
        result[label]={'pass_1_voxels':len(a),'pass_2_voxels':len(b),'median_cm':float(np.median(distances)),
                       'p95_cm':float(np.percentile(distances,95))}
    return result


def main():
    base=Path(sys.argv[1])
    baseline=json.loads((HISTORY/'report.json').read_text())
    by_run={r['run']:r for r in baseline['runs']}
    result={}
    for run in RUNS:
        work=base/run
        index=np.load(work/'index.npy')
        cloud=np.memmap(work/'static.xyz',dtype='<f4',mode='r').reshape(-1,3)
        fi,t0,t,pos,rots,_,path,rough,pivot,_=shared_poses(run,index,by_run[run])
        tree=cKDTree(path[rough,:2])
        elapsed=(t-t0)*1e-9
        clouds=[pass_clouds(cloud,index,fi,p,r,elapsed,pivot,tree,path) for p,r in zip(pos,rots)]
        result[run]={'shared_xy_grid':measure(clouds,0.),'shifted_xy_grid':measure(clouds,.5)}
        print(run,result[run],flush=True)
    (OUT/'nonground_repeat.json').write_text(json.dumps({
        'method':'Shared rough corridors enlarged to 4 m; non-ground W2 points with local z 0.10–2 m, sensor XY range <=12m, 0.12 m voxel centroids. Keep only 1m XY cells observed (six or more voxels) in both legs for both poses. Bidirectional 3D nearest distances, with no post alignment, on the jointly-supported cells. Repeat after shifting support grid by half a cell. Captures overlap consistency; also sensitive to occlusion and different surfaces.',
        'runs':result},ensure_ascii=False,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
