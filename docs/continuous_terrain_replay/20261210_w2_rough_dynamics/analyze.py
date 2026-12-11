"""Compare observed W2 label rates within matched motion and route segments."""
from collections import defaultdict
import json
from pathlib import Path
import sys

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree

OUT=Path(__file__).resolve().parent
W2=OUT.parent/'20261210_w2_pose_ab'
sys.path.insert(0,str(W2))
import compare_w2 as w

RUNS=('1059','1110','1118')


def signal_grid(path,t0):
    im=np.load(path)
    raw=(im['stamp_ns']-t0)*1e-9
    mag=np.linalg.norm(im['acceleration'],axis=1)
    gz=im['angular_velocity'][:,2]
    t=np.arange(raw[0],raw[-1],.01)
    vibrations=np.full_like(t,np.nan)
    yaw=np.full_like(t,np.nan)
    for ids in np.split(np.arange(len(raw)),np.flatnonzero(np.diff(raw)>.05)+1):
        ok=(t>=raw[ids[0]])&(t<=raw[ids[-1]])
        if ok.sum()<100:
            continue
        x=np.interp(t[ok],raw[ids],mag[ids])
        hp=x-gaussian_filter1d(x,20)
        vibrations[ok]=np.sqrt(gaussian_filter1d(hp**2,25))
        yaw[ok]=np.interp(t[ok],raw[ids],gz[ids])
    return t,vibrations,yaw


def local_sample(p):
    return p[(np.sum(p[:,:2]**2,axis=1)<10.**2)&(p[:,2]>.05)&(p[:,2]<1.8)]


def cells(p,f,positions,rotations,step):
    # Common reference is the midpoint of the two previously aligned maps.
    # Only route-repeat support is identified here, without using the labels.
    q=(rotations[0][f].apply(p)+positions[0][f]+rotations[1][f].apply(p)+positions[1][f])*.5
    k=np.floor(q/np.array([step,step,.5])).astype('i8')+(1<<14)
    assert not len(k) or (k.min()>=0 and k.max()<(1<<15))
    return (k[:,0]*(1<<15)+k[:,1])*(1<<15)+k[:,2]


def count_cells(candidates):
    k,n=np.unique(np.concatenate(candidates),return_counts=True)
    return set(k[n>=6].tolist())


def fixed_candidates(index,fi,status,dynamic,pos,rot,before,selection,step):
    frames=[]
    seen=[[],[]]
    for i,j in enumerate(fi):
        if not selection[i]:
            frames.append((np.empty(0,dtype=np.int64),np.empty(0,dtype=np.int64)))
            continue
        _,off,n,_,g,_,do,dn,reject=index[j]
        kept_obstacles=local_sample(status[off+g:off+n])
        dyn_obstacles=local_sample(dynamic[do:do+dn-reject])
        s,d=[cells(p,i,pos,rot,step) for p in (kept_obstacles,dyn_obstacles)]
        frames.append((s,d))
        # Count unique scan/cell observations; every scan is a separate sample.
        seen[int(not before[i])].append(np.unique(np.r_[s,d]))
    repeated=set.intersection(*(count_cells(leg) for leg in seen))
    assert len(repeated)>25,len(repeated)
    canonical=np.array(sorted(repeated))
    return np.array([[np.isin(s,canonical).sum(),np.isin(d,canonical).sum()] for s,d in frames]),len(repeated)


def compare_pairs(rows):
    if not rows:
        return {'pairs':0}
    metric={}
    for key in ('ground_all','repeat_nonground'):
        weak,strong=[np.array([pair[j][key] for pair in rows]) for j in (0,1)]
        good=np.isfinite(weak)&np.isfinite(strong)
        metric[key]={'pairs':int(good.sum()),
                     'weak_pct':100*float(np.median(weak[good])),
                     'strong_pct':100*float(np.median(strong[good])),
                     'paired_delta_pp':100*float(np.median((strong-weak)[good])),
                     'strong_higher_count':int(np.count_nonzero(strong[good]>weak[good]))}
    return {'matched_groups':len(rows),'weak_vibration_rms':float(np.median([p[0]['shake'] for p in rows])),
            'strong_vibration_rms':float(np.median([p[1]['shake'] for p in rows])),
            'metrics':metric}


def rank_within_route(t,rough,xy,speed,pivot,yaw,ground,persisted,t0):
    outgoing=t<pivot
    route=xy[outgoing]
    steps=np.linalg.norm(np.diff(route,axis=0),axis=1)
    dt=np.diff(t[outgoing])
    steps[(steps<.006)|(dt>.6)]=0
    arc=np.r_[0,np.cumsum(steps)]
    station=arc[cKDTree(route).query(xy)[1]]
    bins=defaultdict(list)
    for i,(when,rms,v,ya,s) in enumerate(zip(t,rough,speed,yaw,station)):
        if (not np.isfinite(rms) or not .25<=v<=1.6 or abs(ya)>.18 or
            abs(when-pivot)<4. or ground[i].sum()<100 or persisted[i].sum()<40):
            continue
        bins[int(not outgoing[i]),int(s//4),int(v//.30)].append(i)
    rows=[]
    def phase(ids):
        return {'clock':w.clock(t0,float(np.median(t[ids]))),
                'shake':float(np.median(rough[ids])),
                'speed':float(np.median(speed[ids])),
                'ground_all':float(ground[ids,1].sum()/ground[ids].sum()),
                'repeat_nonground':float(persisted[ids,1].sum()/persisted[ids].sum())}
    for (_,st,_),idx in bins.items():
        if len(idx)<12:
            continue
        chosen=np.array(idx)[np.argsort(rough[idx])]
        n=max(3,len(chosen)//4)
        a,b=phase(chosen[:n]),phase(chosen[-n:])
        if b['shake']-a['shake']<.15:
            continue
        rows.append((a,b,st))
    return rows


def analyze(run,cache,old,base):
    trial=cache/run
    index=np.load(trial/'index.npy')
    historical=np.load(old/run/'index.npy')
    assert len(index)==len(historical) and np.array_equal(index[:,:6],historical)
    fi,t0,t,pos,rot,_,path,_,pivot,_=w.shared_poses(run,index,base)
    dt=(t-t0)*1e-9
    ti,a,yr=signal_grid(w.HISTORY/'replay_data'/run/'imu.npz',t0)
    vibration=np.interp(dt,ti,a)
    yaw=np.interp(dt,ti,yr)
    move_dist=np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1)
    delta=dt[1:]-dt[:-1]
    speeds=move_dist/delta
    speeds[delta>.4]=np.nan
    speed=np.abs(np.r_[speeds[0],gaussian_filter1d(np.nan_to_num(speeds,nan=0.),3)])
    src=np.memmap(trial/'static.xyz',dtype='<f4',mode='r').reshape(-1,3)
    dyn=np.memmap(trial/'dynamic.xyz',dtype='<f4',mode='r').reshape(-1,3)
    assert len(src)==index[-1,1]+index[-1,2] and len(dyn)==index[-1,6]+index[-1,7]
    ground=index[fi][:,[4,8]]
    other=np.column_stack([index[fi,2]-index[fi,4],index[fi,7]-index[fi,8]])
    outgoing=dt<pivot
    sel=(np.arange(len(fi))>=35)&np.isfinite(vibration)&(abs(dt-pivot)>4.)
    result={'run':run,'identical_static_frame_counts_to_previous_W2':len(index),
            'all_frames':len(fi),'all_ground_return_rejection_pct':100*float(ground[:,1].sum()/ground.sum()),
            'all_nonground_dynamic_label_pct':100*float(other[:,1].sum()/other.sum()),'profiles':{}}
    for resolution in (.30,.40):
        points,n_cells=fixed_candidates(index,fi,src,dyn,pos,rot,outgoing,sel,resolution)
        rows=rank_within_route(dt,vibration,path[:,:2],speed,pivot,yaw,ground,points,t0)
        sums=points.sum(axis=0)
        part={'recurrent_cells':n_cells,'recurrent_obstacle_points':int(sums.sum()),
              'all_recurrent_dynamic_pct':100*float(sums[1]/sums.sum()),
              'matched':compare_pairs(rows),'group_rows':rows}
        result['profiles'][str(resolution)]=part
    return result


def main():
    cache,old=map(Path,sys.argv[1:3])
    b=json.loads((w.HISTORY/'report.json').read_text())
    bases={r['run']:r for r in b['runs']}
    data=[]
    for run in RUNS:
        r=analyze(run,cache,old,bases[run])
        data.append(r)
        for k,v in r['profiles'].items():
            print(run,k,v['recurrent_cells'],v['matched'],flush=True)
    summary={str(k):compare_pairs([q for r in data for q in r['profiles'][str(k)]['group_rows']])
             for k in (.30,.40)}
    report={'runs':data,'pooled':summary,
        'method':'Ground rejected by W2 is the exact multiset difference between preprocessed ground and the previously stored W2 retained ground; non-ground labels use the exact corresponding difference within the occupancy grid. Non-ground points in the same 3D cells seen in >=6 different scans on both outgoing and return legs are likely persistent candidates; cells are built from both classifications before comparing, without human ground-truth labels. Use local range under 10 m and 0.05–1.8 m height, 0.50 m vertical bin. Compare highest/lowest vibration quartiles within the same bag, travel direction, 4m road location, 0.30m/s speed bin, excluding turns faster than 0.18rad/s and the far-end turn. Require at least 12 observations and 0.15m/s^2 vibration separation per group. The actual packets have no independent reviewed motion labels.'}
    (OUT/'observed_label_rates.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(summary,flush=True)


if __name__=='__main__':
    main()
