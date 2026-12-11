"""Accumulate identical offline W2 returns with two pose sources."""
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

OUT=Path(__file__).resolve().parent
HISTORY=OUT.parent/'20261210_xyzirt_fastlio'
sys.path.insert(0,str(HISTORY))
from compare import BAGS, RUNS, bag_data, series, nearest, interpolate, clock

GRID=.20
ROI=.80
LABELS=('LeGO-LOAM','FAST-LIO2')
COLORS=('#295486','#c4572d')


def anchors(run, frames, static):
    d=HISTORY/'replay_data'/run
    raw=np.load(d/'scan_times.npy')
    original=np.genfromtxt(d/'trajectory.csv',delimiter=',',names=True,
                            dtype=[('stamp_ns','i8')]+[(k,'f8') for k in ('x','y','z','qx','qy','qz','qw')])
    link,error=nearest(raw[:,2],original['stamp_ns'])
    assert np.max(abs(error))<6_000_000
    assert np.all(np.diff(link)>0)
    source=raw[link,0]
    frame_idx=np.flatnonzero(np.isin(frames[:,0],source))
    chosen=np.searchsorted(source,frames[frame_idx,0])
    assert np.array_equal(source[chosen],frames[frame_idx,0])
    orientation=Rotation.from_quat(np.column_stack([original[k][chosen] for k in ('qx','qy','qz','qw')]))
    trans=np.column_stack([original[k][chosen] for k in ('x','y','z')])
    imu_in_veh_r,imu_in_veh_t=static['veh','imu_link']
    trans+=orientation.apply(imu_in_veh_r.inv().apply(-imu_in_veh_t))
    return frame_idx, trans, orientation*imu_in_veh_r.inv(), raw[link[chosen],2]


def interpolate_rot(t, ps, rs, q):
    seconds=(t-t[0])*1e-9
    query=(q-t[0])*1e-9
    result=np.column_stack([np.interp(query,seconds,ps[:,k]) for k in range(3)])
    return result,Slerp(seconds,rs)(query)


def shared_poses(run,frames,baseline):
    folder=BAGS/f'mapping_2026-12-10_{run}'
    m,topics,static=bag_data(folder)
    t0=m['starting_time']['nanoseconds_since_epoch']
    tl,l_xyz,l_rot=series(topics['/aft_mapped_to_init'])
    ti,ins,_=series(topics['/odom_by_imu_gnss'])
    map_from_vmap,t_map=static['map','vmap']
    vveh_from_veh,t_veh=static['vveh','veh']
    lp=map_from_vmap.apply(l_xyz+l_rot.apply(t_veh))+t_map
    lr=map_from_vmap*l_rot*vveh_from_veh
    fi,fp,fr,ends=anchors(run,frames,static)
    t=frames[fi,0]
    # PCL transport can truncate the raw lidar header to microsecond resolution.
    tl_micros=tl//1000*1000
    t_micros=t//1000*1000
    i_exact=np.isin(t_micros,tl_micros)
    insertion=np.clip(np.searchsorted(tl_micros,t_micros),1,len(tl)-1)
    keep=(t_micros>=tl_micros[0])&(t_micros<=tl_micros[-1])
    keep&=(i_exact | ((tl_micros[insertion]-tl_micros[insertion-1])<=650_000_000))
    # Do not interpolate a vehicle pose across a backend correction.
    step=np.linalg.norm(np.diff(lp,axis=0),axis=1)
    keep&=(i_exact | (step[insertion-1]<=.85))
    latest_ins,ok=interpolate(ends,ti,ins,120_000_000)
    keep&=ok
    fi,t,fp,fr,ends,latest_ins=fi[keep],t[keep],fp[keep],fr[keep],ends[keep],latest_ins[keep]
    exact=i_exact[keep]
    assert len(t)>1200 and exact.sum()>310,(run,len(t),exact.sum())
    lego_pos,lego_rot=interpolate_rot(tl_micros,lp,lr,t//1000*1000)

    anchor0=ends[0]
    initial=ends<anchor0+1_500_000_000
    assert len(np.flatnonzero(initial))>9
    im=np.load(HISTORY/'replay_data'/run/'imu.npz')
    im_keep=(im['stamp_ns']>=anchor0)&(im['stamp_ns']<anchor0+1_500_000_000)
    g=im['acceleration'][im_keep].mean(axis=0)
    g/=np.linalg.norm(g)
    up=np.array([0.,0.,1.])
    tilt=Rotation.from_rotvec(np.cross(g,up)/np.linalg.norm(np.cross(g,up))*np.arccos(g@up))
    fr=tilt*fr
    fp=tilt.apply(fp)
    a,b=lego_rot[0].apply([1.,0.,0.]),fr[0].apply([1.,0.,0.])
    yaw=np.arctan2(a[1],a[0])-np.arctan2(b[1],b[0])
    align=Rotation.from_euler('z',yaw)
    positions=(lego_pos-lego_pos[initial].mean(axis=0),align.apply(fp-fp[initial].mean(axis=0)))
    rotations=(lego_rot,align*fr)
    center=sum(positions)*.5
    elapsed=(t-t0)*1e-9
    windows=np.array([w['elapsed_s'] for w in baseline['rough_windows']])
    rough=np.any((elapsed[:,None]>=windows[None,:])&(elapsed[:,None]<windows[None,:]+2),axis=1)
    dist=np.linalg.norm(latest_ins[:,:2]-latest_ins[initial,:2].mean(axis=0),axis=1)
    pivot=float(elapsed[np.argmax(dist)])
    return fi,t0,t,positions,rotations,exact,center,rough,pivot,float(np.rad2deg(yaw))


def zone_grid(path,phase=0.):
    start=np.floor((path.min(axis=0)-ROI-phase)/GRID).astype(int)
    end=np.floor((path.max(axis=0)+ROI-phase)/GRID).astype(int)+1
    xx,yy=np.meshgrid(np.arange(start[0],end[0]),np.arange(start[1],end[1]),indexing='ij')
    ij=np.column_stack([xx.ravel(),yy.ravel()])
    centers=(ij+.5)*GRID+phase
    mask=cKDTree(path).query(centers,distance_upper_bound=ROI)[0]<ROI
    return start,np.array(mask).reshape(xx.shape)


def cells(xyz,ids,zone,phase=0.):
    dims=zone[1].shape
    ij=np.floor((xyz[:,:2]-phase)/GRID).astype(np.int32)-zone[0]
    keep=(ij[:,0]>=0)&(ij[:,0]<dims[0])&(ij[:,1]>=0)&(ij[:,1]<dims[1])
    grid=ij[keep]
    z=xyz[keep,2]
    scan=ids[keep]
    in_zone=zone[1][grid[:,0],grid[:,1]]
    x,y=grid[in_zone].T
    z,scan=z[in_zone],scan[in_zone]
    key=x*dims[1]+y
    ordering=np.lexsort((z,key))
    key,z,scan=key[ordering],z[ordering],scan[ordering]
    begin=np.r_[0,np.flatnonzero(np.diff(key))+1]
    finish=np.r_[begin[1:],len(key)]
    thickness={}
    medians={}
    for i,j in zip(begin,finish):
        if j-i<5 or len(set(scan[i:j]))<3:
            continue
        low,mid,high=np.interp(np.array([.05,.50,.95])*(j-i-1),np.arange(j-i),z[i:j])
        thickness[int(key[i])]=float(high-low)
        medians[int(key[i])]=float(mid)
    return thickness,medians


def repeat_height(xyz,ids,pose_before,zone,phase):
    outbound=pose_before[ids]
    _,a=cells(xyz[outbound],ids[outbound],zone,phase)
    _,b=cells(xyz[~outbound],ids[~outbound],zone,phase)
    return {k:abs(a[k]-b[k]) for k in a.keys() & b.keys()}


def summarize(a,b):
    ids=sorted(a.keys()&b.keys())
    assert len(ids)>=10,len(ids)
    left,right=[np.array([values[k] for k in ids]) for values in (a,b)]
    return {'eligible':dict(zip(LABELS,[len(a),len(b)])),'common_cells':len(ids),
            'faster_smaller_cells':int((right<left).sum()),
            'paired_delta_median_cm':100*float(np.median(right-left)),
            'metrics':{name:{'median_cm':100*float(np.median(v)),'p95_cm':100*float(np.percentile(v,95)),
                             'cells_ge_20_cm':int((v>=.20).sum()),'cells_ge_10_cm':int((v>=.10).sum())}
                       for name,v in zip(LABELS,(left,right))}}


def transform_ground(points,index,fi,r,p):
    transformed=[]
    for i,j in enumerate(fi):
        start,n=index[j,3:5]
        xyz=points[start:start+n]
        transformed.append((r[i].apply(xyz)+p[i]).astype('f4',copy=False))
    return np.concatenate(transformed)


def voxel_keys(points):
    indices=np.floor(points/GRID).astype(np.int64)
    base=1<<18
    assert np.max(abs(indices))<base//2
    ix,iy,iz=(indices+base//2).T
    return (ix*base+iy)*base+iz


def bin_sums(points):
    key=voxel_keys(points)
    k,rev,n=np.unique(key,return_inverse=True,return_counts=True)
    sums=np.column_stack([np.bincount(rev,points[:,i]) for i in range(3)])
    return k,n,sums


def voxel_map(points,index,fi,rot,translation):
    chunks=[]
    for begin in range(0,len(fi),90):
        block=[]
        for i in range(begin,min(begin+90,len(fi))):
            start,count=index[fi[i],1:3]
            block.append((rot[i].apply(points[start:start+count])+translation[i]).astype('f4',copy=False))
        chunks.append(bin_sums(np.concatenate(block)))
    keys,counts,sums=map(np.concatenate,zip(*chunks))
    _,inv=np.unique(keys,return_inverse=True)
    weights=np.bincount(inv,counts)
    return np.column_stack([np.bincount(inv,sums[:,i])/weights for i in range(3)]).astype('<f4')


def write_pcd(name,p):
    with (OUT/name).open('wb') as f:
        header=(f'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                f'WIDTH {len(p)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(p)}\nDATA binary\n')
        f.write(header.encode())
        p.tofile(f)


def calculate(run,base,baseline):
    work=base/run
    meta=json.loads((work/'summary.json').read_text())
    index=np.load(work/'index.npy')
    assert len(index)==meta['output_frames']==meta['counts']['published']
    cloud=np.memmap(work/'static.xyz',dtype='<f4',mode='r').reshape(-1,3)
    ground=np.memmap(work/'ground.xyz',dtype='<f4',mode='r').reshape(-1,3)
    assert int(index[-1,1]+index[-1,2])==len(cloud)
    assert int(index[-1,3]+index[-1,4])==len(ground)
    fi,t0,t,pos,rots,exact,path,rough,pivot,yaw=shared_poses(run,index,baseline)
    elapsed=(t-t0)*1e-9
    before=elapsed<pivot
    ids=np.repeat(np.arange(len(fi),dtype=np.int32),index[fi,4])
    # Fixed shared cells cover the driving corridor of strong-vibration windows.
    # Points from either pass may fill those cells, including a later revisit.
    zone=zone_grid(path[rough,:2])
    shifted=zone_grid(path[rough,:2],phase=.10)
    modes=('thickness','strong_vibration_only','repeat_ghost','thickness_shifted','repeat_ghost_shifted',
           'exact_backend_thickness','exact_backend_repeat_ghost')
    results={n:[] for n in modes}
    clouds=[]
    accumulated_ground=[]
    for i,label in enumerate(LABELS):
        p=transform_ground(ground,index,fi,rots[i],pos[i])
        accumulated_ground.append(p)
        results['thickness'].append(cells(p,ids,zone)[0])
        use=rough[ids]
        results['strong_vibration_only'].append(cells(p[use],ids[use],zone)[0])
        results['thickness_shifted'].append(cells(p,ids,shifted,.10)[0])
        results['repeat_ghost'].append(repeat_height(p,ids,before,zone,0.))
        results['repeat_ghost_shifted'].append(repeat_height(p,ids,before,shifted,.10))
        use=exact[ids]
        results['exact_backend_thickness'].append(cells(p[use],ids[use],zone)[0])
        results['exact_backend_repeat_ghost'].append(repeat_height(p[use],ids[use],before,zone,0.))
        model=voxel_map(cloud,index,fi,rots[i],pos[i])
        filename=f'{run}_{"lego" if i==0 else "fastlio2"}_w2_static.pcd'
        write_pcd(filename,model)
        clouds.append({'file':filename,'points':len(model)})
        print(run,label,'voxel map',len(model),flush=True)

    exact_t=t[exact]
    window=(t>=exact_t[0])&(t<=exact_t[-1])
    equal_p,equal_r=interpolate_rot(exact_t,pos[1][exact],rots[1][exact],t[window])
    equal_ground=transform_ground(ground,index,fi[window],equal_r,equal_p)
    same_ids=ids[window[ids]]
    metrics={}
    for name, pair in results.items():
        metrics[name]=summarize(*pair)
    for name,mapping in (('thickness',lambda p,i:cells(p,i,zone)[0]),
                         ('repeat_ghost',lambda p,i:repeat_height(p,i,before,zone,0.))):
        inputs=[p[window[ids]] for p in accumulated_ground]+[equal_ground]
        cells_multi=[mapping(p,same_ids) for p in inputs]
        common=set.intersection(*(set(v) for v in cells_multi))
        assert len(common)>=10,len(common)
        values=[{k:m[k] for k in common} for m in cells_multi]
        raw=summarize(values[0],values[1])
        cadence=summarize(values[0],values[2])
        metrics['equal_pose_cadence_'+name]={'frames':int(window.sum()),'anchors':int(exact.sum()),
            'common_cells':len(common),'lego':raw['metrics']['LeGO-LOAM'],
            'fastlio':raw['metrics']['FAST-LIO2'],'fastlio_resampled':cadence['metrics']['FAST-LIO2']}
    return {'run':run,'capture':meta,'matching':{'same_input_frames':len(fi),'exact_backend':int(exact.sum()),
                'same_static_input_points':int(index[fi,2].sum()),'same_ground_input_points':int(index[fi,4].sum()),
                'strong_vibration_input_frames':int(rough.sum()),'vibration_windows':len(baseline['rough_windows']),
                'first':clock(t0,elapsed[0]),'last':clock(t0,elapsed[-1]),
                'original_motion_pair_p95_ms':1e-6*float(np.percentile(abs(index[fi,5]),95)),
                'yaw_alignment_deg':yaw,'outbound_return_split_s':pivot},
            'maps':dict(zip(LABELS,clouds)), 'results':metrics}


def plot(report):
    f='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(f)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=f).get_name(),
                         'axes.unicode_minus':False,'axes.spines.top':False})
    fig,axs=plt.subplots(2,2,figsize=(11,7),layout='constrained')
    fig.suptitle('三趟上午录包：同一份 W2 静态点，仅替换位姿')
    cases=[('thickness','颠簸走廊地面厚度 P95'),('repeat_ghost','去返程地面双层间距 P95'),
           ('strong_vibration_only','仅累积强振动帧，地面厚度 P95'),
           ('exact_backend_repeat_ghost','仅后端同帧，去返程双层间距 P95')]
    x=np.arange(3)
    for ax,(key,label) in zip(axs.flat,cases):
        for i,(name,color) in enumerate(zip(LABELS,COLORS)):
            y=[r['results'][key]['metrics'][name]['p95_cm'] for r in report]
            bars=ax.bar(x+(i-.5)*.34,y,.34,label=name,color=color)
            ax.bar_label(bars,fmt='%.1f',padding=3)
        ax.set_xticks(x,RUNS)
        ax.set(title=label,ylabel='cm',ylim=(0,ax.get_ylim()[1]*1.15))
        ax.grid(axis='y',alpha=.22)
        ax.legend(frameon=False)
    fig.savefig(OUT/'comparison.png',dpi=160)
    plt.close(fig)


def main():
    base=Path(sys.argv[1])
    baseline=json.loads((HISTORY/'report.json').read_text())
    by_run={r['run']:r for r in baseline['runs']}
    requested=sys.argv[2:] or list(RUNS)
    reports=[]
    for run in requested:
        r=calculate(run,base,by_run[run])
        (OUT/f'{run}_metrics.json').write_text(json.dumps(r,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
        reports.append(r)
        print(run,r['matching'],r['results']['thickness'],r['results']['repeat_ghost'],flush=True)
    if set(requested)==set(RUNS):
        report={'runs':reports,'method':{
           'W2':'Existing isolated W2 ground classifier at 0.22 m and guarded dynamic filter dilation 1. One regenerated veh-frame stream per run. Recorded nearest INS pose within 15 ms drives the common dynamic filter, never FAST or LeGO.',
           'mapping':'Same finite point identities and 0.20 m 3D voxel centroids. Poses use full attitude, with FAST leveled by initial stationary IMU gravity and a fixed initial yaw alignment. No later rigid registration or fit. Exact raw scan timestamps, LeGO Slerp/linear interpolation in intervals <=650 ms, excluding interpolation across >0.85 m backend jumps.',
           'ROI':'A fixed shared path, averaged from initially aligned poses, within 0.8 m of prior high-vibration windows; ground metrics use common occupied cells in both maps. Also tested a 0.10 m shift in grid origin.',
           'thickness':'Ground return P95–P05 per 0.20 m XY cell, at least five observations from at least three scans. Quantiles are aggregated across common cells.',
           'repeat_ghost':'Split outgoing vs returning at the farthest INS reference distance from the starting location. Measure absolute difference in median ground Z between passes on common cells supported by at least five observations and three scans per pass. Proxy for vertical duplicate ground layers in revisited areas, no obstacle labels.',
           'matched_cadence':'Repeat with backend-exact frames and with all shared points while interpolating downsampled FAST at the same raw scan IDs used as the LeGO backend anchors. No interpolation across long timing gaps or backend jumps in selected frames.'}}
        (OUT/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
        plot(reports)


if __name__=='__main__':
    main()
