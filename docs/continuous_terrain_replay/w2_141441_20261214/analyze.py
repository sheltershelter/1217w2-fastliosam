"""Offline SQLite read only. Run from ros2_ws after sourcing Humble + W2."""
import sqlite3, math, json, bisect, collections, datetime, sys
from pathlib import Path
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from collections import Counter
def ts(st): return st.sec+st.nanosec*1e-9
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def wrap(d): return math.degrees(math.remainder(d,math.tau))
def fmt(t):return datetime.datetime.fromtimestamp(t,datetime.timezone(datetime.timedelta(hours=8))).strftime('%H:%M:%S.%f')[:-3]
def read(tag):
    names='''/chassis/state /chassis/measured_twist /tracking/state /tracking/metrics /tracking/input_timing /local_planning/input_timing /brake /cmd_vel /local_planning/curve_profiled_path /local_planning/navigation_fallback /move_base_simple/goal /global_planning/path /rosout /tf /tf_static /ndt_out/ndt_pose /grid_cost_map/local_occupancy_grid_map /odom_by_imu_gnss'''.split()
    data=collections.defaultdict(list)
    for f in sorted(Path('bags/W2_navigation_20261214_'+tag).glob('*.db3')):
        db=sqlite3.connect(f.as_uri()+'?mode=ro' if f.is_absolute() else f.resolve().as_uri()+'?mode=ro',uri=True)
        types={i:(n,get_message(ty)) for i,n,ty in db.execute('select id,name,type from topics') if n in names}
        for t,i,arr in db.execute('select timestamp,topic_id,data from messages where topic_id in ('+','.join(map(str,types))+') order by timestamp'):
            n,ty=types[i]
            m=deserialize_message(arr,ty)
            data[n].append((t/1e9,m))
        db.close()
    for v in data.values(): v.sort(key=lambda a:a[0])
    return data
def subset(seq,a,b): return [(t,m) for t,m in seq if a<=t<b]
def last(seq,t): return seq[bisect.bisect_right(seq,t,key=lambda p:p[0])-1]
def summary(data):
    for n in data:
        print(n,len(data[n]))
    for n in ['/chassis/state','/local_planning/input_timing','/tracking/metrics','/tf','/ndt_out/ndt_pose']:
        if data[n]: print(n,str(data[n][-1][1])[:1350])
    for t,m in data['/rosout']:
        if 'alignment' in m.msg.lower() or m.name=='global_planning': print(fmt(t),t,m.msg)
    goals=data['/move_base_simple/goal']
    for i,(t,g) in enumerate(goals):
        end=goals[i+1][0] if i+1<len(goals) else 1e11
        def sel(n):return [m for rx,m in subset(data[n],t-0.005,end-0.005)]
        print('GOAL',i+1,t,fmt(t),round(g.pose.position.x,2),round(g.pose.position.y,2),'path',[(len(m.poses),m.header.stamp==g.header.stamp) for m in sel('/global_planning/path')])
        print('mode',Counter(m.mode for m in sel('/local_planning/navigation_fallback')),'curves',Counter(len(m.trajectory.path.poses) for m in sel('/local_planning/curve_profiled_path')))
        print('ctrl',Counter(m.data for m in sel('/tracking/state')),Counter(m.data for m in sel('/brake')))
        for n in ['/cmd_vel','/chassis/measured_twist']:
            v=[getattr(m,'twist',m) for m in sel(n)]
            if v:print(n,'vmin/max',min(m.linear.x for m in v),max(m.linear.x for m in v),'wmin/max',min(m.angular.z for m in v),max(m.angular.z for m in v))
def diagnose(data):
    import tempfile, subprocess, re, csv
    home=Path(__file__).resolve().parent
    logs=Path.home()/'.ros/log/local_planning_17253_1797228877421.log'
    events=[]; rows=[]; brief=[]; inputs=[]; transient=[]
    if logs.exists():
        events=[float(x) for x in re.findall(r'\[WARN\] \[([\d.]+)\] \[local_planning\]: Start alignment aborted',logs.read_text())]
    assert any(v.header.frame_id=='map' and v.child_frame_id=='odom' and v.transform.rotation.w==1 and v.transform.translation.x==v.transform.translation.y==v.transform.translation.z==0 for _,m in data['/tf_static'] for v in m.transforms)
    tf=[(rx,u) for rx,m in data['/tf'] for u in m.transforms if u.header.frame_id=='odom' and u.child_frame_id=='veh']
    timing=[json.loads(m.data) for rx,m in data['/tracking/input_timing']]
    odom={m.header.stamp.sec*10**9+m.header.stamp.nanosec:m.twist.twist.linear.x for rx,m in data['/odom_by_imu_gnss']}
    for rx,m in data['/tracking/metrics']:
        a=json.loads(m.data)
        if a['stop_reason']!='start alignment permission or sweep map stale': continue
        t=a['stamp_ns']*1e-9
        timing_row=min(timing,key=lambda p:abs(p['stamp_ns']-a['stamp_ns']))
        assert abs(timing_row['stamp_ns']-a['stamp_ns'])<1e6
        v=odom[timing_row['odom_last_stamp_ns']]
        permit=last(data['/local_planning/navigation_fallback'],t)[1]
        assert permit.mode==3
        transient.append(dict(time=fmt(t),map_age_s=round(t-ts(permit.ndt_pose.header.stamp),6),odom_v=round(v,5)))
    goals=data['/move_base_simple/goal']
    for i,(rx,g) in enumerate(goals):
        path=[m for t,m in data['/global_planning/path'] if m.header.stamp==g.header.stamp and m.poses]
        assert len(path)==1
        seq=sorted([(ts(m.issued_at),m) for t,m in data['/local_planning/navigation_fallback'] if m.goal_stamp==g.header.stamp],key=lambda p:p[0])
        turns=[(t,m) for t,m in seq if m.mode==3]
        start,first=turns[0]; end=next(t for t,m in seq if t>turns[-1][0])
        assert all(m.mode==0 for t,m in seq if t>=end)
        if events: assert abs(events[i]-end)<0.002
        center=first.ndt_pose.pose.position
        def dist(p): return 100*math.hypot(p.x-center.x,p.y-center.y)
        goal_yaw=yaw(first.ndt_pose.pose.orientation)
        block=[]
        for tick,permit in turns+[(end,None)]:
            tr_rx,tr=last(tf,tick)
            _,ndt=last(data['/ndt_out/ndt_pose'],tick)
            _,grid=last(data['/grid_cost_map/local_occupancy_grid_map'],tick)
            _,wheel=last(data['/chassis/measured_twist'],tick)
            pose=tr.transform.translation
            assert tr.header.stamp==ndt.header.stamp and abs(dist(pose)-dist(ndt.pose.position))<0.001
            if permit:
                grid=next(m for _,m in data['/grid_cost_map/local_occupancy_grid_map'] if m.header.stamp==permit.ndt_pose.header.stamp)
            grid_tr=next(m for _,m in tf if m.header.stamp==grid.header.stamp)
            a=yaw(tr.transform.rotation)
            ga=yaw(grid_tr.transform.rotation)
            c,s=math.cos(ga),math.sin(ga)
            dx,dy=center.x-pose.x,center.y-pose.y
            gx,gy=center.x-grid_tr.transform.translation.x,center.y-grid_tr.transform.translation.y
            x,y=c*gx+s*gy,-s*gx+c*gy
            info=grid.info
            assert info.width==info.height==100
            geo=[x,y,math.remainder(a-ga,math.tau),math.remainder(goal_yaw-a,math.tau),info.origin.position.x,info.origin.position.y,info.resolution]
            high_cost=0
            for idx,value in enumerate(grid.data):
                if value<=50:continue
                cx=info.origin.position.x+idx%100*info.resolution
                cy=info.origin.position.y+idx//100*info.resolution
                if math.hypot(max(0,cx-x,x-cx-info.resolution),max(0,cy-y,y-cy-info.resolution))<=.50:high_cost+=1
            inputs.append(' '.join(map(str,geo+list(grid.data))))
            r=dict(goal=i+1,time=fmt(tick),seconds=round(tick-start,3),mode=3 if permit else 0,
                pivot_offset_cm=round(dist(pose),3),heading_error_deg=round(wrap(goal_yaw-a),3),
                dx_cm=round(-dx*100,3),dy_cm=round(-dy*100,3),grid_age_ms=round(1000*(tick-ts(grid.header.stamp)),2),ndt_age_ms=round(1000*(tick-ts(tr.header.stamp)),2),
                tf_arrival_lead_ms=round(1000*(tick-tr_rx),2),wheel_age_ms=round(1000*(tick-ts(wheel.header.stamp)),2),
                high_cost_050=high_cost,wheel_v=wheel.twist.linear.x,wheel_w=wheel.twist.angular.z,scan_ns=tr.header.stamp.sec*10**9+tr.header.stamp.nanosec)
            rows.append(r);block.append(r)
        wheel=subset(data['/chassis/measured_twist'],start,end)
        travelled=sum((b-a)*abs(m.twist.linear.x) for (a,m),(b,_) in zip(wheel,wheel[1:]))
        chassis=[json.loads(m.data) for t,m in subset(data['/chassis/state'],start,end)]
        assert any(m['state']=='ACTIVE' for m in chassis)
        brief.append(dict(goal=i+1,request=fmt(rx),path_points=len(path[0].poses),authorized=fmt(start),aborted=fmt(end),
            seconds=round(end-start,2),start_error_deg=block[0]['heading_error_deg'],end_error_deg=block[-1]['heading_error_deg'],
            prev_offset_cm=block[-2]['pivot_offset_cm'],max_before_cm=max(r['pivot_offset_cm'] for r in block[:-1]),
            abort_offset_cm=block[-1]['pivot_offset_cm'],after_500ms_cm=round(dist(last(tf,end+.5)[1].transform.translation),3),
            wheel_peak_abs_w=round(max(abs(m.twist.angular.z) for t,m in wheel),3),wheel_abs_v_integral_mm=round(travelled*1000,2),
            peak_abs_sent_w=round(max(abs(m['angular_sent']) for m in chassis),4),fault_codes=sorted({m['fault_code'] for m in chassis})))
    with tempfile.TemporaryDirectory() as tmp:
        exe=tmp+'/probe'
        subprocess.run(['g++','-std=c++17','-O2','-Isrc/planning/local_planning/include',str(home.parent/'w2_history_20261212/turn030.cpp'),'-o',exe],check=True)
        results=subprocess.run([exe],input='\n'.join(inputs)+'\n',text=True,capture_output=True,check=True).stdout.splitlines()
    assert len(results)==len(rows)
    for r,line in zip(rows,results):
        full,center,body,guard,half=map(int,line.split())
        r.update(body_cells_clear=body,with_drift_and_050=half)
    with (home/'cycles.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    stats=dict(bag='W2_navigation_20261214_141441',matched_abort_logs=len(events),goals=brief,transient=transient,
        total_cmd=len(data['/cmd_vel']),nonzero_v=sum(m.linear.x!=0 for t,m in data['/cmd_vel']),
        nonempty_curves=sum(bool(m.trajectory.path.poses) for t,m in data['/local_planning/curve_profiled_path']),
        nonzero_w=sum(m.angular.z!=0 for t,m in data['/cmd_vel']),brake_true=sum(m.data for t,m in data['/brake']))
    (home/'summary.json').write_text(json.dumps(stats,indent=2)+'\n')
    print(Counter((r['mode'],r['body_cells_clear'],r['with_drift_and_050']) for r in rows))
    print(stats)
if __name__=='__main__':
    data=read(sys.argv[1] if len(sys.argv)>1 else '141441')
    if len(sys.argv)==1: diagnose(data)
    else: summary(data)
