#!/usr/bin/env python3
"""Read-only W2 rosbag SQLite geometry replay. No ROS node or publishers."""
import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import sqlite3

import numpy as np
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer

L, W = 0.696, 0.580
OLD_R = 0.905
MARGINS = (0.0, 0.05, 0.10, 0.15)
WINDOWS = (15, 20, 25, 30)
GROUND_Z = -0.1225
MAX_SAFE_COST = 50
STEP_DEG = 0.5
EPS = 1e-10


def ns(t):
    return t.sec * 10**9 + t.nanosec


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def wrap(theta):
    return math.remainder(theta, 2 * math.pi)


class Bag:
    def __init__(self, db):
        self.conn = sqlite3.connect(db.resolve().as_uri()+'?mode=ro', uri=True)
        self.topics = {n:(i,t) for i,n,t in self.conn.execute('select id,name,type from topics')}
        self.start, self.end = self.conn.execute('select min(timestamp),max(timestamp) from messages').fetchone()

    def read(self, name, lo=None):
        i, t = self.topics[name]
        cls = get_message(t)
        for rx, data in self.conn.execute(
            'select timestamp,data from messages where topic_id=? and timestamp>=? order by timestamp',
            (i, self.start if lo is None else lo),
        ):
            yield rx, deserialize_message(data, cls)

    def rel(self, time_ns):
        return round((time_ns-self.start)*1e-9, 6)


def closest_past(rows, at):
    i = bisect_right(rows, at, key=lambda z:z[0])-1
    return rows[i][1] if i >= 0 else None


def sat_boxes(xs, ys, dx, dy, a, b, theta, half_grid):
    """Closed intersection of one rotated rectangle and axis-aligned grid cells."""
    c, s = math.cos(theta), math.sin(theta)
    x, y = xs-dx, ys-dy
    return ((np.abs(x) <= abs(c)*a+abs(s)*b+half_grid+EPS) &
            (np.abs(y) <= abs(s)*a+abs(c)*b+half_grid+EPS) &
            (np.abs(c*x+s*y) <= a+(abs(c)+abs(s))*half_grid+EPS) &
            (np.abs(-s*x+c*y) <= b+(abs(c)+abs(s))*half_grid+EPS))


def sweep(xs, ys, x, y, theta, delta, h, margin):
    a, b = L/2+margin, W/2+margin
    n = max(1, math.ceil(abs(math.degrees(delta))/STEP_DEG))
    # Between sample angles, no point of the expanded rectangle can move more than this.
    extra = 2*math.hypot(a,b)*math.sin(abs(delta)/(4*n))
    mask = np.zeros(xs.shape, dtype=bool)
    for th in np.linspace(theta, theta+delta, n+1):
        mask |= sat_boxes(xs,ys,x,y,a+extra,b+extra,th,h)
    return mask


def classify(cost, mask):
    return ('occupied' if np.any(mask & (cost>MAX_SAFE_COST)) else
            'unknown' if np.any(mask & (cost<0)) else 'clear')


def cloud_points(m):
    # The recorded W2 streams are PointCloud2 in veh; reject unexpected layouts.
    assert m.header.frame_id == 'veh' and m.row_step == m.width*m.point_step
    fmt = ('>' if m.is_bigendian else '<') + 'f4'
    fields = {f.name:f for f in m.fields}
    assert all(fields[k].datatype==7 and fields[k].count==1 for k in ('x','y','z'))
    dtype = np.dtype(dict(names=('x','y','z'), formats=[fmt]*3,
                          offsets=[fields[k].offset for k in ('x','y','z')], itemsize=m.point_step))
    p = np.frombuffer(m.data,dtype=dtype,count=m.width*m.height)
    x,y,z = (p[k] for k in ('x','y','z'))
    good = np.isfinite(x+y+z)&(x>=-.8)&(x<=8)&(np.abs(y)<=2.5)&(np.abs(z)<=3)
    return np.stack([x[good],y[good],z[good]],axis=1)


def covered_world_cells(R, T, x, y, res):
    # Reproduce the W2 occupancy veto's footprint projection, using its four separating axes.
    cx,cy = (R @ np.array([x,y,GROUND_Z])+T)[:2]
    u,v = R[:2,0]*(res/2), R[:2,1]*(res/2)
    ex,ey = np.abs(u)+np.abs(v)
    lim = 1e-8*res
    covered = []
    for ix in range(math.floor((cx-ex+lim)/res),math.floor((cx+ex-lim)/res)+1):
        for iy in range(math.floor((cy-ey+lim)/res),math.floor((cy+ey-lim)/res)+1):
            dx,dy = (ix+.5)*res-cx, (iy+.5)*res-cy
            def separated(a,b):
                return abs(dx*a[1]-dy*a[0]) > abs(b[0]*a[1]-b[1]*a[0])+res/2*(abs(a[0])+abs(a[1]))+EPS
            if not separated(u,v) and not separated(v,u):
                covered.append((ix,iy))
    return (math.floor(cx/res), math.floor(cy/res)), covered


def count_range(times, lo, hi, available_at):
    return [s for s,rx in times if lo<=s<hi and rx<=available_at]


def span(values):
    return [int(min(values)),float(np.median(values)),int(max(values))] if values else []


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('bag', type=Path, help='W2 16:08 db3')
    p.add_argument('out', type=Path, help='Output directory')
    args=p.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    b=Bag(args.bag)
    goals=list(b.read('/move_base_simple/goal'))
    paths=[(t,m) for t,m in b.read('/global_planning/path') if len(m.poses)>1]
    grids=list(b.read('/grid_cost_map/local_occupancy_grid_map'))
    tf_msgs=list(b.read('/tf'))
    fallback=list(b.read('/local_planning/navigation_fallback'))
    cmd=list(b.read('/cmd_vel'))
    brake=list(b.read('/brake'))
    tf=Buffer(cache_time=Duration(seconds=300))
    for _,m in b.read('/tf_static'):
        for v in m.transforms: tf.set_transform_static(v,'recording')
    dynamic=[]
    for rx,m in tf_msgs:
        for v in m.transforms:
            tf.set_transform(v,'recording')
            if (v.header.frame_id,v.child_frame_id)==('odom','veh'): dynamic.append((rx,ns(v.header.stamp)))
    matrices={}
    def pose(st):
        if st not in matrices:
            v=tf.lookup_transform('map','veh',Time(nanoseconds=st)).transform
            q=v.rotation
            matrices[st]=(Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix(),
                          np.array([v.translation.x,v.translation.y,v.translation.z]),yaw(q))
        return matrices[st]

    turns={}
    needed=set()
    scan_starts=[]
    for n in (14,15):
        t0=goals[n-1][0]; t1=goals[n][0] if n<len(goals) else b.end+1
        path_rx,path=next((rx,m) for rx,m in paths if t0<=rx<t1)
        pa,pb=[pp.pose.position for pp in path.poses[:2]]
        target=math.atan2(pb.y-pa.y,pb.x-pa.x)
        _,_,start_yaw=pose(closest_past(dynamic,path_rx))
        turn=dict(goal=n,goal_bag_sec=b.rel(t0),path_bag_sec=b.rel(path_rx),
                  start_heading_deg=math.degrees(start_yaw),target_heading_deg=math.degrees(target),
                  signed_degrees=math.degrees(wrap(target-start_yaw)),frames=[],
                  recorded_modes=dict(Counter(int(m.mode) for rx,m in fallback if t0<=rx<t1)),
                  recorded_nonzero_cmd=sum(abs(m.linear.x)+abs(m.angular.z)>1e-6 for rx,m in cmd if t0<=rx<t1),
                  recorded_brake=dict(Counter(str(m.data) for rx,m in brake if t0<=rx<t1)))
        for rx,g in grids:
            if not (t0<=rx<t1): continue
            st=ns(g.header.stamp)
            assert g.header.frame_id=='veh' and abs(g.info.origin.orientation.w-1)<1e-6
            R,T,grid_yaw=pose(st)
            recent=closest_past(dynamic,rx)
            _,center,body_yaw=pose(recent)
            dw=center[:2]-T[:2]
            c,s=math.cos(grid_yaw),math.sin(grid_yaw)
            px,py=c*dw[0]+s*dw[1],-s*dw[0]+c*dw[1]
            theta, delta=wrap(body_yaw-grid_yaw),wrap(target-body_yaw)
            res=float(g.info.resolution); h=res/2
            ox,oy=g.info.origin.position.x,g.info.origin.position.y
            ca=math.floor((px-OLD_R-2*h-ox)/res); cb=math.ceil((px+OLD_R+2*h-ox)/res)
            ra=math.floor((py-OLD_R-2*h-oy)/res); rb=math.ceil((py+OLD_R+2*h-oy)/res)
            assert 0<=ca<cb<g.info.width and 0<=ra<rb<g.info.height
            col,row=np.meshgrid(np.arange(ca,cb+1), np.arange(ra,rb+1))
            xs=ox+(col+.5)*res; ys=oy+(row+.5)*res
            cost=np.asarray(g.data).reshape(g.info.height,g.info.width)[row,col]
            old=np.hypot(np.maximum(np.abs(xs-px)-h,0),np.maximum(np.abs(ys-py)-h,0))<=OLD_R+EPS
            masks={m:sweep(xs,ys,px,py,theta,delta,h,m) for m in MARGINS}
            assert all(np.all(~mask|old) for mask in masks.values())
            assert all(np.all(~masks[a]|masks[d]) for a,d in zip(MARGINS,MARGINS[1:]))
            stationary_mask=sat_boxes(xs,ys,px,py,L/2,W/2,theta,h)
            assert np.all(~stationary_mask|masks[0.0])
            lookup={}
            for iy,ix in np.argwhere(old & (cost<0)):
                key,area=covered_world_cells(R,T,xs[iy,ix],ys[iy,ix],res)
                lookup[int(iy),int(ix)] = (key,area)
                needed.add(key); needed.update(area)
            turn['frames'].append(dict(rx=rx,st=st,res=res,cost=cost,old=old,masks=masks,
                                       static=stationary_mask,col=col,row=row,xs=xs,ys=ys,
                                       keys=lookup,tf_in_recording_at_receipt=st<=recent,
                                       pivot=[px,py],theta=theta,delta=delta,post_path=rx>=path_rx))
            scan_starts.append(st)
        turns[n]=turn

    # History is diagnostic only, not a free-space assertion. Preserve vetoes across the whole footprint.
    ground=defaultdict(list); ng=defaultdict(list); ng_points=defaultdict(list)
    scan_seen={}; res=turns[15]['frames'][0]['res']
    need=np.asarray(tuple(needed)); lo=need.min(axis=0); hi=need.max(axis=0)
    for topic,out in [('/all_lidars_preprocessed_ground_ros',ground),
                      ('/all_lidars_preprocessed_without_ground_ros',ng)]:
        ok=skip=0
        for rx,m in b.read(topic,min(scan_starts)-38*10**9):
            st=ns(m.header.stamp)
            try: R,T,_=pose(st)
            except Exception as e:
                if type(e).__name__ not in ('LookupException','ConnectivityException','ExtrapolationException'): raise
                skip+=1
                continue
            ok+=1
            pts=cloud_points(m)
            projected=pts.copy(); projected[:,2]=GROUND_Z
            xy=(projected @ R.T + T)[:,:2]
            coords=np.floor(xy/res).astype(np.int32)
            if coords.size==0: continue
            short=np.all((coords>=lo)&(coords<=hi),axis=1)
            coords,xy,pt_z=coords[short],xy[short],pts[short,2]
            for c in map(tuple,np.unique(coords,axis=0)):
                if c not in needed: continue
                out[c].append((st,rx))
                if out is ng:
                    point_sel=np.all(coords==c,axis=1)
                    ng_points[c].append((st,rx,xy[point_sel],pt_z[point_sel]))
        scan_seen[topic]=[ok,skip]

    result=dict(bag=str(args.bag),model={'length_m':L,'width_m':W,'pivot':'veh origin (assumed body center)',
             'old_disk_m':OLD_R,'rectangular_extra_margin_per_side_m':MARGINS,
             'angle_step_deg':STEP_DEG,'max_safe_cost':MAX_SAFE_COST,
             'note':'No control output or runtime code change. Ground evidence is a screen only, not proof of a clear blind area.'},
             history_scans_ok_skipped=scan_seen,turns={})

    for n,T in turns.items():
        frames=T['frames']; records=[]; total_cells=defaultdict(Counter)
        for F in frames:
            cost,old,masks,st,rx=(F[k] for k in ('cost','old','masks','st','rx'))
            unknown=(cost<0)
            classifications={}
            for ij,(key,area) in F['keys'].items():
                age_ground=count_range(ground[key],st-38*10**9,st,rx)
                ever_veto=set(s for k in area for s in count_range(ng[k],st-38*10**9,st,rx))
                classifications[ij]={
                    'world_key':list(key),
                    'last_ground_age_sec':round((st-max(age_ground))*1e-9,3) if age_ground else None,
                    'last_nonground_age_sec':round((st-max(ever_veto))*1e-9,3) if ever_veto else None,
                    'windows':{}
                }
                for window in WINDOWS:
                    g=len(set(s for s in age_ground if s>=st-window*10**9))
                    v=sum(s>=st-window*10**9 for s in ever_veto)
                    verdict='veto_nonground' if v else 'ground_candidate' if g>=2 else 'insufficient_ground'
                    classifications[ij]['windows'][window]=dict(ground_frames=g,nonground_frames=v,result=verdict)
            F['evidence']=classifications
            rec=dict(rx_sec=b.rel(rx),grid_stamp_sec=b.rel(st),post_path=F['post_path'],
                     tf_in_recording_at_grid_receipt=F['tf_in_recording_at_receipt'],
                     pivot_offset_m=round(math.hypot(*F['pivot']),5),old_cells=int(old.sum()),
                     old_unknown=int((old&unknown).sum()),old_status=classify(cost,old),margins={},unknowns=[])
            for m,mask in masks.items():
                rec['margins'][m]=dict(swept_cells=int(mask.sum()),inside_unknown=int((mask&unknown).sum()),
                                        outside_unknown=int((old&~mask&unknown).sum()),status=classify(cost,mask),
                                        windows={win:dict(Counter(v['windows'][win]['result'] for ij,v in classifications.items() if mask[ij])) for win in WINDOWS})
            for ij,v in classifications.items():
                loc=(int(F['col'][ij]),int(F['row'][ij]))
                inside=[m for m,mask in masks.items() if mask[ij]]
                total_cells[loc]['unknown_frames']+=1
                for m in inside: total_cells[loc][f'inside_{m:.2f}']+=1
                rec['unknowns'].append(dict(grid_cell=list(loc),center_m=[round(F['xs'][ij],3),round(F['ys'][ij],3)],
                                            inside_margins=inside,**v))
            records.append(rec)

        summary={}
        for margin in MARGINS:
            stat=[r['margins'][margin] for r in records]
            summary[margin]={'cells_min_med_max':span([s['swept_cells'] for s in stat]),
               'inside_unknown_min_med_max':span([s['inside_unknown'] for s in stat]),
               'outside_unknown_min_med_max':span([s['outside_unknown'] for s in stat]),
               'verdicts':dict(Counter(s['status'] for s in stat)),
               'possible_geometry_clear_after_ground_screen_only':{win:sum(s['status']!='occupied' and s['inside_unknown']==s['windows'][win].get('ground_candidate',0) for s in stat) for win in WINDOWS},
               'evidence_cell_frames_by_window':{win:dict(sum((Counter(s['windows'][win]) for s in stat),Counter())) for win in WINDOWS}}
        # Unit controls on BAG geometry: create a synthetic clear grid, add one cell each inside/outside.
        injections={}
        for margin in MARGINS:
            outcome=Counter(); examples=[]
            for F in frames:
                mask=F['masks'][margin]; old=F['old']; cost=F['cost']
                outside=np.argwhere(old&~mask)
                moved=np.argwhere(mask&~F['static']&(cost>=0)&(cost<=MAX_SAFE_COST))
                if not len(moved): moved=np.argwhere(mask&~F['static'])
                assert len(moved)>0 and len(outside)>0
                def nearest(coords):
                    return tuple(min(coords,key=lambda q:math.hypot(F['xs'][tuple(q)],F['ys'][tuple(q)])))
                inj=nearest(moved); neg=nearest(outside)
                zeros=np.zeros(cost.shape,dtype=np.int8)
                assert classify(zeros,mask)=='clear'; outcome['synthetic_clear_pass']+=1
                plus=zeros.copy(); plus[inj]=100
                assert classify(plus,mask)=='occupied'; outcome['in_sweep_hard_rejected']+=1
                replay=cost.copy(); replay[inj]=100
                assert classify(replay,mask)=='occupied'; outcome['in_sweep_hard_overrides_original_unknown']+=1
                neggrid=zeros.copy(); neggrid[neg]=100
                assert classify(neggrid,mask)=='clear' and classify(neggrid,old)=='occupied'; outcome['outside_sweep_hard_ignored_in_geometry_control']+=1
                uk=zeros.copy(); uk[inj]=-1
                assert classify(uk,mask)=='unknown'; outcome['unevidenced_unknown_rejected']+=1
                examples.append([inj,neg])
            injections[margin]=dict(outcome)
            if margin==.05:
                for F,pair in zip(frames,examples): F['example_cells']=pair

        # Example: first grid at or after nonempty global path receipt.
        j=next(i for i,F in enumerate(frames) if F['post_path']); F=frames[j]
        _,Tgrid,ygrid=pose(F['st']); cs,sn=math.cos(ygrid),math.sin(ygrid)
        mat=np.array([[cs,-sn],[sn,cs]])
        for item, (ij,(_,area)) in zip(records[j]['unknowns'],F['keys'].items()):
            if .05 not in item['inside_margins']: continue
            events=defaultdict(list)
            for key in area:
                for st,rx,xy,z in ng_points[key]:
                    if F['st']-15*10**9<=st<F['st'] and rx<=F['rx']:
                        for (x,y),zz in zip((xy-Tgrid[:2])@mat,z):
                            events[st].append([x,y,zz])
            item['example_veto_points']=[{'scan_bag_sec':b.rel(st),'point_count':len(pts),
                'projected_grid_xy_and_source_veh_z_ranges_m':np.round(np.stack([np.min(pts,axis=0),np.max(pts,axis=0)]),3).tolist(),
                'inside_guarded_point_sweep_for_margin_m':{m:int(np.count_nonzero(sweep(
                    np.asarray(pts)[:,0],np.asarray(pts)[:,1],*F['pivot'],F['theta'],F['delta'],0,m))) for m in MARGINS}}
                for st,pts in sorted(events.items())]
        result['turns'][n]={**{k:v for k,v in T.items() if k!='frames'},
            'frame_count':len(frames),'after_path_count':sum(r['post_path'] for r in records),
            'old_verdicts':dict(Counter(r['old_status'] for r in records)),
            'old_unknown_min_med_max':span([r['old_unknown'] for r in records]),
            'max_pivot_reprojection_m':max(r['pivot_offset_m'] for r in records),
            'tf_available_at_grid_receipt_count':sum(r['tf_in_recording_at_grid_receipt'] for r in records),
            'margins':summary,'injection_results':injections,
            'example':records[j],
            'union_cell_counts':[dict(cell=list(k),**v) for k,v in sorted(total_cells.items())],
            'frames':records}
        T['sample']=F

    (args.out/'turn_sweep_comparison.json').write_text(json.dumps(result, indent=2)+'\n')
    plot(turns,args.out/'turn_sweep_comparison.png')
    for key,v in result['turns'].items():
        print('goal', key, round(v['signed_degrees'],2), 'frames',v['frame_count'],'baseline',v['old_verdicts'])
        for m,stats in v['margins'].items(): print(' ',m,stats)
        print(' margin .05 controls',v['injection_results'][.05])


def plot(turns,path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle,Circle,Patch
    fig,axes=plt.subplots(1,2,figsize=(10,5.4),layout='constrained')
    clrs=dict(outside='#f9dfaf',inside='#e67e22',veto='#b52c35',supported='#55a68a')
    for ax,(n,T) in zip(axes,turns.items()):
        F=T['sample']; x,y,h=F['xs'],F['ys'],F['res']/2
        for ij in map(tuple,np.argwhere(F['old'])):
            cost=F['cost'][ij]; inside=F['masks'][.05][ij]; v=F['evidence'].get(ij)
            color='#d3e7fe' if inside else '#f5f7f9'
            if cost>50: color='#5b5966'
            if cost<0:
                color=clrs['outside'] if not inside else clrs['inside']
                if inside and v['windows'][25]['result']=='veto_nonground': color=clrs['veto']
                if inside and v['windows'][25]['result']=='ground_candidate': color=clrs['supported']
            ax.add_patch(Rectangle((x[ij]-h,y[ij]-h),h*2,h*2,fc=color,ec='#a5abb4',lw=.6))
            if cost<0: ax.text(x[ij],y[ij],f'{x[ij]:+.2f}\n{y[ij]:+.2f}',ha='center',va='center',fontsize=7,color='white' if color==clrs['veto'] else '#232831')
        px,py=F['pivot']; ax.add_patch(Circle((px,py),OLD_R,fill=False,ls='--',color='#59667c',lw=1.5))
        a,b=L/2+.05,W/2+.05
        for th,col,ls in [(F['theta'],'#16417d','-'),(F['theta']+F['delta'],'#16417d',':')]:
            box=np.array([[-a,-b],[a,-b],[a,b],[-a,b],[-a,-b]]); cs,sn=math.cos(th),math.sin(th)
            box=box @ np.array([[cs,sn],[-sn,cs]])+np.array([px,py]); ax.plot(box[:,0],box[:,1],color=col,ls=ls,lw=1.5)
        th=F['theta']+F['delta']; ax.arrow(px,py,.46*math.cos(th),.46*math.sin(th),width=.012,color='#154986',length_includes_head=True)
        ax.set(xlim=(-1.2,1.2),ylim=(-1.2,1.2),xlabel='veh x (m): forward',ylabel='veh y (m): left',aspect='equal',
               title=f"Goal {n} | {T['signed_degrees']:+.1f} deg | first grid after path")
    fig.legend(handles=[Patch(fc='#d3e7fe',label='Known in sweep'),Patch(fc=clrs['outside'],label='Unknown outside sweep'),
       Patch(fc=clrs['inside'],label='Unknown in sweep / insufficient evidence'),Patch(fc=clrs['supported'],label='Historical ground (25 s screen only)'),
       Patch(fc=clrs['veto'],label='Non-ground veto (25 s)'),Patch(fc='#5b5966',label='Hard grid')],
       loc='outside lower center' if tuple(int(v) for v in matplotlib.__version__.split('.')[:2])>=(3,7) else 'lower center',ncol=3,fontsize=8,
       bbox_to_anchor=(.5,-.06))
    fig.savefig(path,dpi=170,bbox_inches='tight')
    plt.close(fig)


if __name__=='__main__':
    main()
