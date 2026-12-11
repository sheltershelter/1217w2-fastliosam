"""Measure signed outgoing/return ground-layer separation at shared map cells."""
import json
from pathlib import Path
import sys

from matplotlib import font_manager, pyplot as plt
from matplotlib.colors import TwoSlopeNorm
import numpy as np
from scipy.spatial import cKDTree

from evaluate import HISTORY, LABELS, OUT, RUNS, graph_correction, position_match, raw_index, w


def aligned_poses(trial,run,t,poses,rot,static):
    cap=trial/'capture'/run
    old=HISTORY/'replay_data'/run
    stamps,p,r=raw_index(cap)
    old_stamps,old_p,old_r=raw_index(old)
    use,end=position_match(stamps,t,cap)
    prev,_=position_match(old_stamps,t,old)
    imu_r,imu_p=static['veh','imu_link']
    ivr=imu_r.inv()
    ivp=ivr.apply(-imu_p)
    common=rot[1][0]*(old_r[prev[0]]*ivr).inv()
    origin=poses[1][0]-common.apply(old_p[prev[0]]+old_r[prev[0]].apply(ivp))
    convert=lambda p,r:(common.apply(p[use]+r[use].apply(ivp))+origin,common*r[use]*ivr)
    estimated=[(poses[0],rot[0]),convert(p,r)]
    names=list(LABELS)
    for mode in ('loop_on','short_return'):
        key=trial/'backend'/mode/run/'keyframes.csv'
        if key.exists():
            pos,opt,_=graph_correction(key,stamps,p,r)
            estimated.append(convert(pos,opt))
            if mode=='short_return':
                names.append('SAM 短折返')
    return names,estimated


def scan_weighted_height(xy,z,scans,zone,phase):
    origin,grid=zone
    ij=np.floor((xy-phase)/w.GRID).astype(np.int32)-origin
    inside=(ij[:,0]>=0)&(ij[:,0]<grid.shape[0])&(ij[:,1]>=0)&(ij[:,1]<grid.shape[1])
    ij,z,scans=ij[inside],z[inside],scans[inside]
    allowed=grid[ij[:,0],ij[:,1]]
    k=(ij[:,0]*grid.shape[1]+ij[:,1])[allowed]
    z,scans=z[allowed],scans[allowed]
    if len(k)<10:
        return {}
    order=np.lexsort((z,scans,k))
    k,z,scans=k[order],z[order],scans[order]
    a=np.r_[0,np.flatnonzero((np.diff(k)!=0)|(np.diff(scans)!=0))+1]
    b=np.r_[a[1:],len(k)]
    scan_median=(z[(a+b-1)//2]+z[(a+b)//2])*.5
    cell=k[a]
    first=np.r_[0,np.flatnonzero(np.diff(cell))+1]
    last=np.r_[first[1:],len(cell)]
    return {int(cell[u]):float(np.median(scan_median[u:v])) for u,v in zip(first,last) if v-u>=3}


def differences(ground,scan,leg,zone,phase,canonical=None):
    fxy=ground[:,:2] if canonical is None else canonical
    values=[scan_weighted_height(fxy[m],ground[m,2],scan[m],zone,phase)
            for m in (leg<0,leg>0)]
    a,b=values
    return {k:b[k]-a[k] for k in a.keys()&b.keys()}


def metric(series,names,zone,phase):
    common=sorted(set.intersection(*(set(x) for x in series)))
    assert len(common)>20,len(common)
    xy=(np.column_stack(np.unravel_index(common,zone[1].shape))+zone[0]+.5)*w.GRID+phase
    metrics={}
    delta=[]
    for name,data in zip(names,series):
        z=np.array([data[k] for k in common])*100.
        delta.append(z)
        metrics[name]={'signed_median_cm':float(np.median(z)),'abs_median_cm':float(np.median(abs(z))),
                       'abs_p95_cm':float(np.percentile(abs(z),95)),
                       'abs_ge_5cm':int(np.sum(abs(z)>=5)),'abs_ge_10cm':int(np.sum(abs(z)>=10))}
    return {'common_cells':len(common),'metrics':metrics},xy,delta


def circular_zone(center,radius,phase):
    x0=np.floor((center-radius-phase)/w.GRID).astype(int)
    x1=np.floor((center+radius-phase)/w.GRID).astype(int)+1
    a,b=np.meshgrid(np.arange(x0[0],x1[0]),np.arange(x0[1],x1[1]),indexing='ij')
    xy=(np.stack((a,b),axis=-1)+.5)*w.GRID+phase
    return x0,np.linalg.norm(xy-center,axis=-1)<=radius


def analyze(trial,cache,run,prior):
    src=cache/run
    index=np.load(src/'index.npy')
    fi,t0,t,pos,rot,exact,path,rough,pivot,_=w.shared_poses(run,index,prior)
    _,_,static=w.bag_data(w.BAGS/f'mapping_2026-12-10_{run}')
    names,estimators=aligned_poses(trial,run,t,pos,rot,static)
    pts=np.memmap(src/'ground.xyz',dtype='<f4',mode='r').reshape(-1,3)
    g=[w.transform_ground(pts,index,fi,r,p) for p,r in estimators]
    ids=np.repeat(np.arange(len(fi),dtype=np.int32),index[fi,4])
    fixed_xy=(g[0][:,:2]+g[1][:,:2])*.5
    elapsed=(t-t0)*1e-9
    center=path[elapsed<elapsed[0]+1.5,:2].mean(axis=0)
    d=np.linalg.norm(path[:,:2]-center,axis=1)
    outbound=(elapsed<pivot-4.)
    inbound=(elapsed>pivot+4.)
    # Force the start-area check to use only observations made on the two
    # near-start passes, independently of the map under evaluation.
    near=d<8.
    leg=np.where(outbound,-1,np.where(inbound,1,0))
    return_leg=leg.copy()
    return_leg[~near]=0
    reports={}
    plots={}
    for phase in (0.,.10):
        zones={'start_4m':(circular_zone(center,4.,phase),return_leg),
               'repeat_corridor':(w.zone_grid(path[:,:2],phase),leg)}
        for region,(zone,frame_leg) in zones.items():
            for fixed in (False,True):
                key=f'{region}_{"fixed_XY" if fixed else "actual_map"}_{phase:.2f}'
                data=[differences(p,ids,frame_leg[ids],zone,phase,fixed_xy if fixed else None)
                      for p in g]
                result,xy,delta=metric(data,names,zone,phase)
                reports[key]=result
                if not fixed and phase==0.:
                    plots[region]=(xy,delta)
    initial=elapsed[outbound&near]
    ending=elapsed[inbound&near]
    notes={'run':run,'scans':len(fi),'evaluation_first':w.clock(t0,elapsed[0]),'evaluation_last':w.clock(t0,elapsed[-1]),
           'start_area_outbound':([w.clock(t0,initial[0]),w.clock(t0,initial[-1])] if len(initial) else None),
           'start_area_return':([w.clock(t0,ending[0]),w.clock(t0,ending[-1])] if len(ending) else None),
           'initial_XY':center.tolist(),'return_nearest_to_start_m':float(d[inbound].min()),'results':reports}
    return notes,names,path,plots


def plot(rows):
    fn='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(fn)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=fn).get_name(),
                         'axes.spines.top':False,'axes.unicode_minus':False})
    fig,axes=plt.subplots(3,3,figsize=(12.8,9),layout='constrained')
    palette=['#285789','#cb623c','#58855b','#87569b']
    fig.suptitle('同一片地面：返程高度减去去程高度',fontsize=16)
    for i,(row,names,path,plots) in enumerate(rows):
        for j,region in enumerate(('start_4m','repeat_corridor')):
            panel=axes[i,j]
            xy,z=plots[region]
            panel.plot(*path[:,:2].T,color='#9b9b9b',lw=.75,alpha=.55)
            cap=10. if region=='start_4m' else 15.
            pts=panel.scatter(*xy.T,c=z[2],s=11,marker='s',cmap='RdBu_r',linewidths=0,
                              norm=TwoSlopeNorm(vmin=-cap,vcenter=0.,vmax=cap))
            panel.set(aspect='equal',title=f"{row['run']} SAM "+('起点周边' if j==0 else '重复走廊'))
            if j==0:
                x,y=row['initial_XY']
                panel.set_xlim(x-4.2,x+4.2);panel.set_ylim(y-4.2,y+4.2)
            else:
                panel.set_xlabel('X（m）')
            fig.colorbar(pts,ax=panel,label='返程 − 去程（cm）',shrink=.71)
        panel=axes[i,2]
        slots=np.arange(2)
        for k,name in enumerate(names):
            ys=[row['results'][r+'_actual_map_0.00']['metrics'][name]['abs_p95_cm']
                for r in ('start_4m','repeat_corridor')]
            bars=panel.bar(slots+(k-1)*.19,ys,.19,color=palette[k],label=name)
            panel.bar_label(bars,fmt='%.1f',fontsize=8,padding=1)
        panel.set(xticks=slots,xticklabels=('起点周边','重复走廊'),ylabel='绝对层间距 P95（cm）',
                  ylim=(0,panel.get_ylim()[1]*1.37))
        panel.legend(frameon=False,fontsize=8,ncol=2)
        panel.grid(axis='y',alpha=.22)
    fig.savefig(OUT/'z_closure.png',dpi=160)
    plt.close(fig)


def main():
    trial,cache=map(Path,sys.argv[1:3])
    baseline=json.loads((HISTORY/'report.json').read_text())
    by_run={r['run']:r for r in baseline['runs']}
    rows=[]
    for run in RUNS:
        row=analyze(trial,cache,run,by_run[run])
        rows.append(row)
        data=row[0]
        print(run,'end distance',data['return_nearest_to_start_m'],data['start_area_outbound'],data['start_area_return'],flush=True)
        for key in ('start_4m_actual_map_0.00','repeat_corridor_actual_map_0.00',
                    'start_4m_actual_map_0.10','repeat_corridor_actual_map_0.10',
                    'start_4m_fixed_XY_0.00','repeat_corridor_fixed_XY_0.00'):
            print(key,data['results'][key],flush=True)
    report={'runs':[r[0] for r in rows],'method':{
        'start_area':'Common XY cells within 4 m of the starting position, built independently using the same W2 scans seen with the vehicle within 8 m of start on outgoing and return passes.',
        'repeat_corridor':'0.8 m around the shared traveled centerline; both passes separated by excluding 4 seconds on either side of the turnaround. Whole overlapping route, all common matched scans with valid W2 and FAST/LeGO pose support.',
        'height_score':'0.20 m cells; each pass has at least 3 scans. First median Z per scan in the cell, then equal-scan-weight median per pass. Report signed return-minus-outgoing median and absolute P95 across common cells shared by all available methods.',
        'sensitivity':'Shift grid by 0.10 m on both axes. Independently fix a canonical XY per original return point from the midpoint of the LeGO and non-SAM FAST estimates; keep height from each map. Actual map results are evaluated using each map actual point XY.',
        'scope':'Vertical closure and repeat overlap, not absolute surveyed elevation. In 1110 W2 evaluation ends before the recorded GNSS/odometry gap.'}}
    (OUT/'z_closure_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    plot(rows)


if __name__=='__main__':
    main()
