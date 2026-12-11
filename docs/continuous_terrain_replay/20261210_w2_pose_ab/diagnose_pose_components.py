"""Locate W2 non-ground repeat mismatch and swap four vehicle pose components."""
import json
import math
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
from matplotlib.colors import TwoSlopeNorm
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from compare_w2 import HISTORY, OUT, clock, shared_poses


BAGS=('1110','1118')
PARTS=('xy','yaw','z','tilt')
PITCH=4.
ALL=(1<<len(PARTS))-1


def global_xyz(points,frame,position,orientation):
    return (orientation[frame].apply(points)+position[frame]).astype('f4')


def pack_voxel(xyz,step):
    k=np.floor(xyz/step).astype(np.int64)+(1<<17)
    assert k.min()>=0 and k.max()<(1<<18)
    packed=k[:,0]*(1<<18)+k[:,1]
    return packed if k.shape[1]==2 else packed*(1<<18)+k[:,2]


def fixed_samples(cloud,index,keep_ids,pos,rot,path,rough,elapsed,pivot,sample_size):
    before=elapsed<pivot
    corridor=cKDTree(path[rough,:2])
    nearby=corridor.query(path[:,:2],distance_upper_bound=17.)[0]<17.
    selected=[[],[]]
    for f,k in enumerate(keep_ids):
        # Prevent the two legs from sharing consecutive views at the turnaround.
        if not nearby[f] or abs(elapsed[f]-pivot)<3.:
            continue
        start,n=index[k,1:3]
        ground=index[k,4]
        source=cloud[start+ground:start+n]
        keep=(np.sum(source[:,:2]**2,axis=1)<=144.)&(source[:,2]>=.10)&(source[:,2]<=2.)
        if not np.any(keep):
            continue
        source=source[keep]
        # Canonical point positions are for region and sample selection only.
        fixed=(rot[0][f].apply(source)+pos[0][f]+rot[1][f].apply(source)+pos[1][f])*.5
        roi=corridor.query(fixed[:,:2],distance_upper_bound=4.)[0]<4.
        if np.any(roi):
            selected[int(not before[f])].append((source[roi],np.full(roi.sum(),f,dtype=np.int32),fixed[roi].astype('f4')))
    result=[]
    for seq in selected:
        p,f,ref=map(np.concatenate,zip(*seq))
        # One physical return per canonical voxel, chosen once even for hybrid maps.
        _,keep=np.unique(pack_voxel(ref,sample_size),return_index=True)
        result.append((p[keep],f[keep],ref[keep]))
    return result


def support(seq,need=6):
    observed=[]
    for _,_,ref in seq:
        ks,count=np.unique(pack_voxel(ref[:,:2],1.),return_counts=True)
        observed.append(set(ks[count>=need]))
    shared=set.intersection(*observed)
    assert len(shared)>30,len(shared)
    return [tuple(v[np.isin(pack_voxel(ref[:,:2],1.),list(shared))] for v in (p,f,ref))
            for p,f,ref in seq],len(shared)


def stations(path,elapsed,pivot):
    outbound=elapsed<pivot
    p=path[outbound,:2]
    dt=np.diff(elapsed[outbound])
    steps=np.linalg.norm(np.diff(p,axis=0),axis=1)
    # Distance follows the shared outgoing track, excluding stationary jitter
    # and without connecting a long recording gap as motion.
    steps[(steps<.004)|(dt>.6)]=0.
    d=np.r_[0,np.cumsum(steps)]
    return cKDTree(p),p,d


def factor_poses(pos,rot):
    yaw=[r.as_euler('ZYX')[:,0] for r in rot]
    tilt=[Rotation.from_euler('z',y).inv()*r for y,r in zip(yaw,rot)]
    modes={}
    for code in range(ALL+1):
        xy_i,yaw_i,z_i,tilt_i=[(code>>k)&1 for k in range(len(PARTS))]
        p=np.column_stack([pos[xy_i][:,:2],pos[z_i][:,2]])
        r=Rotation.from_euler('z',yaw[yaw_i])*tilt[tilt_i]
        modes[code]=(p,r)
    for a,b in [(0,0),(ALL,1)]:
        assert np.allclose(modes[a][0],pos[b])
        assert np.max((modes[a][1]*rot[b].inv()).magnitude())<1e-10
    return modes


def percentile(vals,p):
    return float(np.percentile(vals,p)*100.)


def measure(a,b,keys):
    da=cKDTree(b).query(a)[0]
    db=cKDTree(a).query(b)[0]
    ds=np.r_[da,db]
    tags=np.r_[keys[0],keys[1]]
    code, count=np.unique(tags,return_counts=True)
    return {'all_p95_cm':percentile(ds,95),'all_median_cm':percentile(ds,50),
            'p95_cm':{int(k):percentile(ds[tags==k],95) for k,n in zip(code,count) if n>=40},
            'median_cm':{int(k):percentile(ds[tags==k],50) for k,n in zip(code,count) if n>=40}}


def explain(vals):
    result={}
    base,fast=vals[0],vals[ALL]
    for i,part in enumerate(PARTS):
        mask=1<<i
        states=[k for k in range(ALL+1) if not k&mask]
        contribution=sum(
            (math.factorial(k.bit_count())*math.factorial(len(PARTS)-k.bit_count()-1)/math.factorial(len(PARTS)))
            *(vals[k|mask]-vals[k]) for k in states)
        result[part]={'allocated_delta_cm':float(contribution),
                      'fast_with_this_component_from_lego_cm':float(vals[ALL^mask]),
                      'lego_with_this_component_from_fast_cm':float(vals[mask])}
    assert np.isclose(sum(v['allocated_delta_cm'] for v in result.values()),fast-base)
    return {'lego_cm':float(base),'fastlio_cm':float(fast),'increase_cm':float(fast-base),'components':result}


def position_report(t0,elapsed,path,pivot,tree,route_distance,centers,leg_points,chosen):
    choices=[]
    route_xy=tree.data
    for k in chosen:
        lo,hi=k*PITCH,(k+1)*PITCH
        on_route=(route_distance>=lo)&(route_distance<hi)
        center=centers[k]
        typical=route_xy[on_route].mean(axis=0) if np.any(on_route) else center
        i0=np.flatnonzero(elapsed<pivot)
        i1=np.flatnonzero(elapsed>=pivot)
        passes=[]
        for i,p in zip((i0,i1),leg_points[k]):
            distances=np.linalg.norm(path[i,:2]-typical,axis=1)
            closest=i[np.argmin(distances)]
            passes.append({'vehicle_pass':clock(t0,elapsed[closest]),'vehicle_distance_to_road_center_m':float(distances.min()),
                           'points':len(p),'point_time_p10_to_p90':[clock(t0,float(v)) for v in np.percentile(elapsed[p],[10,90])]})
        choices.append({'station':int(k),'outbound_station_m':[float(lo),float(hi)],
                        'shared_road_center_xy_m':typical.tolist(),
                        'shared_feature_xy_m':center.tolist(),'passes':passes})
    return choices


def evaluate(run,index,cloud,data,exact_only=False,sample_size=.12):
    fi,t0,t,pos,rot,exact,path,rough,pivot,_=data
    elapsed=(t-t0)*1e-9
    mask=exact if exact_only else np.ones(len(fi),dtype=bool)
    # Frame identifiers remain positions in the original paired series.
    samples,_=collect(cloud,index,fi,pos,rot,path,rough,elapsed,pivot,mask,sample_size)
    route,_,route_distance=stations(path,elapsed,pivot)
    cloud_sets,n_cells=support(samples)
    keys=[(route_distance[route.query(ref[:,:2])[1]]//PITCH).astype(int) for _,_,ref in cloud_sets]
    support_per_patch=[]
    for ids in keys:
        k,n=np.unique(ids,return_counts=True)
        support_per_patch.append(set(k[n>=40]))
    supported=sorted(set.intersection(*support_per_patch))
    scores={}
    for code,(p,r) in factor_poses(pos,rot).items():
        transformed=[global_xyz(local,frame,p,r) for local,frame,ref in cloud_sets]
        scores[code]=measure(*transformed,keys)
    global_effects=explain({k:v['all_p95_cm'] for k,v in scores.items()})
    global_effects['median_metric']=explain({k:v['all_median_cm'] for k,v in scores.items()})
    location={}
    leg_points={}
    centers={}
    heading=[r.as_euler('ZYX')[:,0] for r in rot]
    diff=np.arctan2(np.sin(heading[1]-heading[0]),np.cos(heading[1]-heading[0]))
    for s in supported:
        ids=[k==s for k in keys]
        leg_points[s]=[c[1][m] for c,m in zip(cloud_sets,ids)]
        centers[s]=np.concatenate([c[2][m,:2] for c,m in zip(cloud_sets,ids)]).mean(axis=0)
        loc=explain({k:v['p95_cm'][s] for k,v in scores.items()})
        rt=[(pos[1][f]-pos[0][f],diff[f]) for f in leg_points[s]]
        loc['fast_relative_to_lego_by_pass']=[
            {'xy_difference_median_cm':(np.median(d[:,:2],axis=0)*100).tolist(),
             'z_difference_median_cm':float(np.median(d[:,2])*100),
             'yaw_difference_median_deg':float(np.rad2deg(np.median(y)))}
            for d,y in rt]
        location[s]=loc
    selected=position_report(t0,elapsed,path,pivot,route,route_distance,centers,leg_points,supported)
    for s in selected:
        s.update(location[s['station']])
    return {'mode':'backend_exact' if exact_only else 'all_shared','sample_voxel_m':sample_size,
            'common_1m_cells':n_cells,'outbound_points':len(cloud_sets[0][0]),'return_points':len(cloud_sets[1][0]),
            'global':global_effects,'segments':selected}


def collect(cloud,index,fi,pos,rot,path,rough,elapsed,pivot,mask,sample_size):
    # Preserve original pose-frame ids for the selected observations.
    selected=np.flatnonzero(mask)
    src=fixed_samples(cloud,index,fi[selected],tuple(p[selected] for p in pos),
                      tuple(r[selected] for r in rot),path[selected],rough[selected],elapsed[selected],pivot,sample_size)
    return [(p,selected[ids],ref) for p,ids,ref in src],selected


def plot(runs):
    font='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name(),
                         'axes.unicode_minus':False,'axes.spines.top':False})
    fig,axs=plt.subplots(2,2,figsize=(12,8),layout='constrained')
    fig.suptitle('同一批 W2 非地面点的去返程重合差与位姿分量')
    for row,(name,data,path) in enumerate(runs):
        main=data['native_density']
        a,b=axs[row]
        a.plot(*path[:,:2].T,color='#a4a4a4',lw=1.1)
        segments=main['segments']
        coords=np.array([s['shared_feature_xy_m'] for s in segments])
        delta=np.array([s['increase_cm'] for s in segments])
        scale=max(1.,float(np.max(abs(delta))))
        pts=a.scatter(*coords.T,c=delta,cmap='RdBu_r',norm=TwoSlopeNorm(vmin=-scale,vcenter=0,vmax=scale),s=45)
        top=sorted(segments,key=lambda s:s['increase_cm'],reverse=True)[:4]
        for s in top:
            xy=s['shared_feature_xy_m']
            a.annotate(f"{s['outbound_station_m'][0]:.0f}–{s['outbound_station_m'][1]:.0f} m",
                       xy,xytext=(4,5),textcoords='offset points',fontsize=8)
        a.set(aspect='equal',title=f'{name} 非地面重合变差的位置',xlabel='X（m）',ylabel='Y（m）')
        fig.colorbar(pts,ax=a,label='FAST − LeGO 的 P95（cm）',shrink=.8)
        entries=[main['global']]+top[:3]
        labels=['全部']+[f"{s['outbound_station_m'][0]:.0f}–{s['outbound_station_m'][1]:.0f} m" for s in top[:3]]
        xx=np.arange(len(entries))
        for i,(part,color,word) in enumerate(zip(PARTS,('#244b82','#d2643e','#557b62','#9362a7'),
                                                 ('XY','航向','Z','横滚与俯仰'))):
            yy=[s['components'][part]['allocated_delta_cm'] for s in entries]
            b.bar(xx+(i-1.5)*.19,yy,.19,label=word,color=color)
        b.axhline(0,color='#888888',lw=1)
        b.set(title='四个分量对重合误差变化的贡献',ylabel='P95 变化（cm）',xticks=xx,xticklabels=labels)
        b.legend(frameon=False,fontsize=8,ncol=2)
        b.grid(axis='y',alpha=.22)
    fig.savefig(OUT/'pose_component_diagnosis.png',dpi=165)
    plt.close(fig)


def main():
    trial=Path(sys.argv[1])
    baseline=json.loads((HISTORY/'report.json').read_text())
    compare={r['run']:r for r in baseline['runs']}
    plotted=[]
    for run in BAGS:
        work=trial/run
        index=np.load(work/'index.npy')
        cloud=np.memmap(work/'static.xyz',dtype='<f4',mode='r').reshape(-1,3)
        data=shared_poses(run,index,compare[run])
        primary=evaluate(run,index,cloud,data)
        exact=evaluate(run,index,cloud,data,exact_only=True)
        grid_sensitivity=evaluate(run,index,cloud,data,sample_size=.16)
        result={'native_density':primary,'backend_exact':exact,'sample_resolution_sensitivity':grid_sensitivity}
        plotted.append((run,result,data[6]))
        print(run,primary['global'],flush=True)
        for s in sorted(primary['segments'],key=lambda s:s['increase_cm'],reverse=True)[:7]:
            print(s,flush=True)
        print(run,'exact and voxel sensitivity',exact['global'],grid_sensitivity['global'],flush=True)
    report={'method':{
        'sampling':'Same raw W2 static point identities in each leg for all pose combinations. Select one measured point per fixed 0.12 m canonical midpoint voxel (0.16 m sensitivity). Keep stationary-local height 0.10–2 m, XY sensor range <=12 m, 4 m from the common rough path, and 1 m XY cells supported on both legs. Exclude 3 s before/after the turn at the farthest point.',
        'location':'Project fixed points onto the outgoing common path, group in 4 m station bins. Selected station grows from the release location along the outbound path. X/Y are in the aligned relative map frame. Points can be observed before/after the vehicle arrives. Times listed are the closest vehicle positions on each leg.',
        'score':'Bidirectional 3D nearest distances between the two observed passes, without post-alignment. Report their P95 on each station bin, with search across neighboring fixed-support cells. This includes residual difference in viewing coverage/occlusion.',
        'decomposition':'Evaluate all 16 combinations of LeGO/FAST vehicle XY translation, yaw about the vehicle origin, Z translation, and remaining roll/pitch. Report the mean marginal effect over all swap orders (Shapley allocation), along with one-component swaps. Component effects describe the existing offline frame alignment and are not surveyed absolute errors. Data have no spatial ground truth.',
        'sensitivity':'Repeat with exact LeGO backend scan identities, and with a coarser canonical sample voxel.'},
        'runs':{r:d for r,d,_ in plotted}}
    (OUT/'pose_component_diagnosis.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    plot(plotted)


if __name__=='__main__':
    main()
