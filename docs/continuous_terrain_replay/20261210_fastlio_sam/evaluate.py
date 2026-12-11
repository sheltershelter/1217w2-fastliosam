"""Evaluate FAST-LIO-SAM backend corrections with fixed W2 points."""
import csv
from pathlib import Path
import json
import sys

import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

OUT=Path(__file__).resolve().parent
W2=OUT.parent/'20261210_w2_pose_ab'
sys.path.insert(0,str(W2))
import compare_w2 as w
from diagnose_pose_components import collect, global_xyz, measure, PITCH, stations, support

RUNS=('1059','1110','1118')
LABELS=('LeGO-LOAM','FAST-LIO2','FAST-LIO-SAM')
HISTORY=w.HISTORY


def raw_index(root):
    dtype=[('stamp_ns','i8')]+[(k,'f8') for k in ('x','y','z','qx','qy','qz','qw')]
    v=np.genfromtxt(root/'trajectory.csv',delimiter=',',names=True,dtype=dtype)
    p=np.column_stack([v[k] for k in ('x','y','z')])
    r=Rotation.from_quat(np.column_stack([v[k] for k in ('qx','qy','qz','qw')]))
    return v['stamp_ns'],p,r


def graph_correction(result,raw_t,p,r):
    keys=np.genfromtxt(result,delimiter=',',names=True)
    assert len(keys)>10
    idx,err=w.nearest(raw_t,np.rint(keys['stamp_s']*1e9).astype(np.int64))
    assert np.max(abs(err))<2_000 and np.all(np.diff(idx)>0)
    new_p=np.column_stack([keys[k] for k in ('x','y','z')])
    new_r=Rotation.from_quat(np.column_stack([keys[k] for k in ('qx','qy','qz','qw')]))
    delta_r=new_r*r[idx].inv()
    delta_p=new_p-delta_r.apply(p[idx])
    secs=(raw_t-raw_t[0])*1.e-9
    window=np.clip(secs,secs[idx[0]],secs[idx[-1]])
    dr=Slerp(secs[idx],delta_r)(window)
    dp=np.column_stack([np.interp(window,secs[idx],delta_p[:,k]) for k in range(3)])
    out_p=dr.apply(p)+dp
    out_r=dr*r
    assert np.max(np.linalg.norm(out_p[idx]-new_p,axis=1))<1e-7
    assert np.max((out_r[idx]*new_r.inv()).magnitude())<1e-7
    return out_p,out_r,idx


def position_match(stamps,target,cloud_dir):
    scan_times=np.load(cloud_dir/'scan_times.npy')
    hit,ds=w.nearest(scan_times[:,2],stamps)
    assert np.max(abs(ds))<6_000_000 and np.all(np.diff(hit)>0)
    original=scan_times[hit,0]
    use=np.searchsorted(original,target)
    assert np.all(original[use]==target)
    return use,scan_times[hit[use],2]


def height_metrics(z,ref,valid):
    delta=(z[valid]-ref[valid])*100
    return {'rms_cm':float(np.sqrt(np.mean(delta**2))),
            'max_abs_cm':float(abs(delta).max()),
            'end_cm':float(delta[-1])}


def rough_z(z,ref,t,valid,window):
    result=[]
    for entry in window:
        low=entry['elapsed_s']
        idx=(t>=low)&(t<low+2)&valid
        if np.count_nonzero(idx)<4:
            continue
        ts=t[idx]-t[idx][0]
        residual=z[idx]-ref[idx]
        det=residual-np.polyval(np.polyfit(ts,residual,1),ts)
        result.append(100*float(np.ptp(det)))
    return {'n':len(result),'median_cm':float(np.median(result))}


def common_cells(buckets):
    ids=sorted(set.intersection(*(set(x) for x in buckets)))
    assert len(ids)>200,len(ids)
    result={}
    for label,series in zip(LABELS,buckets):
        p=np.array([series[i] for i in ids])*100
        result[label]={'median_cm':float(np.median(p)), 'p95_cm':float(np.percentile(p,95)),
                       'cells_ge_20cm':int(np.count_nonzero(p>=20))}
    return {'common_cells':len(ids),'methods':result}


def score_loops(directory,start):
    with (directory/'loops.csv').open() as f:
        accepted=list(csv.DictReader(f))
    all_candidates=[]
    for line in (directory/'backend.log').read_text().splitlines():
        if line.startswith('loop_candidate '):
            _,ts,other,flag,score=line.split()
            score=float(score)
            all_candidates.append({'current':w.clock(start,float(ts)-start*1e-9),
                                   'history':w.clock(start,float(other)-start*1e-9),
                                   'accepted':flag=='1',
                                   'fitness_m2':score if np.isfinite(score) else None})
    assert sum(x['accepted'] for x in all_candidates)==len(accepted)
    return {'candidates':len(all_candidates),'accepted':len(accepted),'events':all_candidates}


def pcd_write(run,p,profile):
    suffix='' if profile=='loop_on' else '_'+profile
    filename=f'{run}_fastlio_sam_w2_static{suffix}.pcd'
    with (OUT/filename).open('wb') as f:
        f.write((f'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                 f'WIDTH {len(p)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(p)}\nDATA binary\n').encode())
        p.astype('<f4',copy=False).tofile(f)
    return {'file':filename,'points':len(p)}


def evaluate(trial,cache,run,prev,profile='loop_on',save_map=True):
    data=cache/run
    index=np.load(data/'index.npy')
    fi,t0,t,poses,rots,exact,path,rough,pivot,_=w.shared_poses(run,index,prev)
    _,topic,static=w.bag_data(w.BAGS/f'mapping_2026-12-10_{run}')
    ref_t,reference,_=w.series(topic['/odom_by_imu_gnss'])
    input_dir=trial/'capture'/run
    raw_t,p,r=raw_index(input_dir)
    off=trial/'backend'/'loop_off'/run
    on=trial/'backend'/profile/run
    p_off,r_off,_=graph_correction(off/'keyframes.csv',raw_t,p,r)
    poff=float(np.linalg.norm(p_off-p,axis=1).max())
    roff=float(np.rad2deg((r_off*r.inv()).magnitude().max()))
    assert poff<.002 and roff<.02,(run,poff,roff)
    p_sam,r_sam,key_idx=graph_correction(on/'keyframes.csv',raw_t,p,r)
    use,true_ends=position_match(raw_t,t,input_dir)
    old_dir=HISTORY/'replay_data'/run
    old_t,p0,r0=raw_index(old_dir)
    old_idx,_=position_match(old_t,t,old_dir)
    imu_rot,imu_p=static['veh','imu_link']
    body_from_veh_r=imu_rot.inv()
    fix=body_from_veh_r.apply(-imu_p)
    world_to_analysis=rots[1][0]*(r0[old_idx[0]]*body_from_veh_r).inv()
    origin=poses[1][0]-world_to_analysis.apply(p0[old_idx[0]]+r0[old_idx[0]].apply(fix))
    as_vehicle_p=lambda p,r:world_to_analysis.apply(p[use]+r[use].apply(fix))+origin
    as_vehicle_r=lambda r:world_to_analysis*r[use]*body_from_veh_r
    positions=(poses[0],as_vehicle_p(p,r),as_vehicle_p(p_sam,r_sam))
    angles=(rots[0],as_vehicle_r(r),as_vehicle_r(r_sam))

    valid_ref,good=w.interpolate(true_ends,ref_t,reference,120_000_000)
    anchor=good&(true_ends<true_ends[0]+1_500_000_000)
    assert anchor.sum()>10 and good.sum()>1200
    iz=valid_ref[:,2]-valid_ref[anchor,2].mean()
    elapsed=(t-t0)*1.e-9
    z=[v[:,2]-v[anchor,2].mean() for v in positions]
    report={
        'run':run,'profile':profile,'input_frames':len(raw_t),'keyframes':len(key_idx),
        'closure':score_loops(on,t0),'loop_off_control_max':{'translation_m':poff,'rotation_deg':roff},
        'same_w2_scans':len(t),'same_w2_static_points':int(index[fi,2].sum()),
        'max_sam_translation_change_m':float(np.linalg.norm(p_sam-p,axis=1).max()),
        'max_sam_orientation_change_deg':float(np.rad2deg((r_sam*r.inv()).magnitude().max())),
        'height':{k:height_metrics(v,iz,good) for k,v in zip(LABELS,z)}}
    # The same cadence as LeGO keyframe times avoids hiding fast sampling in a
    # smaller number of points per 2 s window.
    report['rough_height']={k:rough_z(v,iz,elapsed,good&exact,prev['rough_windows']) for k,v in zip(LABELS,z)}
    xyz=np.memmap(data/'static.xyz',dtype='<f4',mode='r').reshape(-1,3)
    gr=np.memmap(data/'ground.xyz',dtype='<f4',mode='r').reshape(-1,3)
    ids=np.repeat(np.arange(len(fi),dtype=np.int32),index[fi,4])
    zone=w.zone_grid(path[rough,:2])
    before=elapsed<pivot
    gs=[w.transform_ground(gr,index,fi,a,b) for a,b in zip(angles,positions)]
    report['ground_thickness']=common_cells([w.cells(g,ids,zone)[0] for g in gs])
    report['ground_out_return']=common_cells([w.repeat_height(g,ids,before,zone,0.) for g in gs])
    # Match the fixed-identity diagnostic, with independent canonical support
    # per leg based on the prior LeGO/FAST baseline, shared with the SAM map.
    samples,_=collect(xyz,index,fi,poses,rots,path,rough,elapsed,pivot,np.ones(len(fi),dtype=bool),.12)
    samples,n_cells=support(samples)
    tree,_,arc=stations(path,elapsed,pivot)
    patch=[(arc[tree.query(ref[:,:2])[1]]//PITCH).astype(int) for _,_,ref in samples]
    output={}
    for label,p,r in zip(LABELS,positions,angles):
        q=[global_xyz(local,frame,p,r) for local,frame,_ in samples]
        output[label]=measure(*q,patch)
    report['nonground']={'support_cells':n_cells,'metrics':output}
    if save_map:
        report['map']=pcd_write(run,w.voxel_map(xyz,index,fi,angles[2],positions[2]),profile)
    return report


def plot(results):
    font='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name(),
                         'axes.spines.top':False,'axes.unicode_minus':False})
    colors=('#365986','#d86e35','#5c8252')
    fig,axes=plt.subplots(2,2,figsize=(11.4,7.1),layout='constrained')
    fig.suptitle('FAST-LIO-SAM 闭环前后，同一批 W2 静态点')
    xx=np.arange(len(results))
    stats=[('高程差 RMS',lambda r,k:r['height'][k]['rms_cm']),
           ('颠簸走廊地面厚度 P95',lambda r,k:r['ground_thickness']['methods'][k]['p95_cm']),
           ('去返程地面层间距 P95',lambda r,k:r['ground_out_return']['methods'][k]['p95_cm']),
           ('非地面去返程重合误差 P95',lambda r,k:r['nonground']['metrics'][k]['all_p95_cm'])]
    for ax,(title,fun) in zip(axes.flat,stats):
        for i,(method,col) in enumerate(zip(LABELS,colors)):
            bars=ax.bar(xx+(i-1)*.24,[fun(r,method) for r in results],.24,label=method,color=col)
            ax.bar_label(bars,fmt='%.1f',padding=2,fontsize=8)
        ax.set(title=title,ylabel='cm',xticks=xx,xticklabels=[r['run'] for r in results],
               ylim=(0,ax.get_ylim()[1]*1.15))
        ax.grid(axis='y',alpha=.22)
        ax.legend(frameon=False,fontsize=8)
    fig.savefig(OUT/'comparison.png',dpi=155)
    plt.close(fig)


def main():
    trial=Path(sys.argv[1]); cache=Path(sys.argv[2])
    profile=sys.argv[3] if len(sys.argv)>3 else 'loop_on'
    run_list=sys.argv[4:] or list(RUNS)
    reference=json.loads((HISTORY/'report.json').read_text())
    by_run={r['run']:r for r in reference['runs']}
    rows=[]
    for run in run_list:
        row=evaluate(trial,cache,run,by_run[run],profile,save_map=profile=='loop_on' or run=='1110')
        rows.append(row)
        print(run,row['closure']['accepted'],row['max_sam_translation_change_m'],flush=True)
        print(run,'height',row['height'],'rough',row['rough_height'],flush=True)
        print(run,'ground',row['ground_thickness'],'repeat',row['ground_out_return'],flush=True)
        print(run,'nonground P95',{k:v['all_p95_cm'] for k,v in row['nonground']['metrics'].items()},flush=True)
    report={'upstream_commit':(trial/'source'/'commit.txt').read_text().strip(),'runs':rows,
            'protocol':'Actual FAST-LIO-SAM ROS2 keyframe radius-search, ICP and GTSAM iSAM2 backend, using XYZIRT FAST-LIO2 odometry and its downsampled motion-compensated clouds. The batch adapter runs the same loop method after each new keyframe and flushes the final queued factor. No GNSS or W2 points are used for loop detection or graph constraints. Historic densely corrected poses are reconstructed by interpolating the SE(3) correction from optimized keyframes and applying it to each matched original odometry pose; identical W2 points and initialization for all results.',
            'metrics':'Compare common valid synchronized W2 scans. Ground thickness is within-cell P95-P05, return-layer separation is absolute inter-leg median Z separation. Non-ground P95 uses the fixed W2 point identities from the earlier position-component diagnostic. INS is a relative-height reference only.'}
    (OUT/f'{profile}_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    if profile=='loop_on':
        plot(rows)


if __name__=='__main__':
    main()
