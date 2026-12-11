"""Evaluate FAST-LIO2 and LeGO-LOAM poses at exact shared lidar scans."""
from datetime import datetime
import json
from pathlib import Path
import sqlite3
import sys
from zoneinfo import ZoneInfo

import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
import numpy as np
import yaml
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation
from tf2_msgs.msg import TFMessage


OUT = Path(__file__).resolve().parent
BAGS = OUT.parents[2] / 'bags'
RUNS = ('1059','1110','1118')
LOCAL = ZoneInfo('Asia/Shanghai')


def ns(t):
    return t.sec*10**9+t.nanosec


def clock(t0,t):
    return datetime.fromtimestamp(t0*1e-9+t,LOCAL).isoformat(timespec='milliseconds')[11:23]


def xyz(p):
    return [p.x,p.y,p.z]


def rot(q):
    return Rotation.from_quat([q.x,q.y,q.z,q.w])


def bag_data(folder):
    m=yaml.safe_load((folder/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    topic_types={'/aft_mapped_to_init':Odometry,'/odom_by_imu_gnss':Odometry,'/tf_static':TFMessage}
    static={}
    data={n:[] for n in topic_types if n!='/tf_static'}
    for split in m['files']:
        p=folder/split['path']
        with sqlite3.connect(p.as_uri()+'?mode=ro',uri=True) as db:
            for name,blob in db.execute('''SELECT t.name,m.data FROM messages m JOIN topics t ON t.id=m.topic_id
                                           WHERE t.name IN (?,?,?) ORDER BY m.timestamp''',tuple(topic_types)):
                msg=deserialize_message(blob,topic_types[name])
                if name=='/tf_static':
                    for tf in msg.transforms:
                        static[tf.header.frame_id,tf.child_frame_id]=(rot(tf.transform.rotation),np.array(xyz(tf.transform.translation)))
                    continue
                expect=('vmap','vveh') if name=='/aft_mapped_to_init' else ('odom','veh')
                assert (msg.header.frame_id,msg.child_frame_id)==expect
                data[name].append((ns(msg.header.stamp),xyz(msg.pose.pose.position),
                                  rot(msg.pose.pose.orientation).as_quat()))
    return m,data,static


def series(rows):
    return np.array([r[0] for r in rows],dtype=np.int64),np.array([r[1] for r in rows]),Rotation.from_quat([r[2] for r in rows])


def nearest(ref,time):
    right=np.clip(np.searchsorted(ref,time),0,len(ref)-1)
    left=np.maximum(0,right-1)
    use=np.where(abs(time-ref[left])<=abs(time-ref[right]),left,right)
    return use,time-ref[use]


def interpolate(query, time, values, allow_ns):
    right=np.clip(np.searchsorted(time,query),1,len(time)-1)
    left=right-1
    ok=(query>=time[0])&(query<=time[-1])&((time[right]-time[left])<=allow_ns)
    ratio=(query-time[left])/(time[right]-time[left])
    v=values[left]+ratio[:,None]*(values[right]-values[left])
    return v,ok


def largest(p,t0,t):
    i=np.argmax(abs(p))
    return {'clock':clock(t0,t[i]),'signed_cm':float(p[i]*100)}


def metric(p,t0,t):
    cm=100*p
    return {'endpoint_cm':float(cm[-1]),'rms_cm':float(np.sqrt(np.mean(cm**2))),
            'p95_abs_cm':float(np.percentile(abs(cm),95)), 'peak':largest(p,t0,t)}


def vib_grid(t0,imu,acceleration,omega):
    ti=(imu-t0)*1e-9
    t=np.arange(ti[0],ti[-1],.01)
    shake=np.full_like(t,np.nan)
    gz=np.full_like(t,np.nan)
    for ids in np.split(np.arange(len(ti)),np.flatnonzero(np.diff(ti)>.05)+1):
        mask=(t>=ti[ids[0]])&(t<=ti[ids[-1]])
        if mask.sum()<80:
            continue
        a=np.interp(t[mask],ti[ids],np.linalg.norm(acceleration[ids],axis=1))
        shake[mask]=a-gaussian_filter1d(a,20)
        gz[mask]=np.interp(t[mask],ti[ids],omega[ids,2])
    return t,shake,gz


def rough_windows(run,t0,start,end,t,lego_ref,fast_ref,ins_ref,good,imu,acc,omega):
    regular,shake,gyro=vib_grid(t0,imu,acc,omega)
    windows=[]
    for left in np.arange(np.ceil(start/2)*2,end-2,2):
        mask=(t>=left)&(t<left+2)
        i=(regular>=left)&(regular<left+2)
        if mask.sum()<4 or not good[mask].all() or i.sum()<190 or not np.isfinite(shake[i]).all():
            continue
        time=t[mask]
        if time[0]-left>.5 or left+2-time[-1]>.5 or np.diff(time).max()>.62:
            continue
        speed=np.linalg.norm(ins_ref[mask,:2][-1]-ins_ref[mask,:2][0])/(time[-1]-time[0])
        if speed<.25:
            continue
        vibration=float(np.sqrt(np.mean(shake[i]**2)))
        out={'run':run,'clock':clock(t0,left),'elapsed_s':float(left),
             'vibration_rms_m_s2':vibration,'speed_m_s':float(speed),
             'mean_abs_yaw_rate_rad_s':float(np.mean(abs(gyro[i])))}
        for name,values in [('lego',lego_ref),('fastlio',fast_ref)]:
            error=values[mask]
            clean=error-np.polyval(np.polyfit(time-time[0],error,1),time-time[0])
            out[name+'_z_error_peak_to_peak_cm']=100*float(np.ptp(error))
            out[name+'_detrended_peak_to_peak_cm']=100*float(np.ptp(clean))
        windows.append(out)
    cutoff=float(np.percentile([row['vibration_rms_m_s2'] for row in windows],75))
    rough=[row for row in windows if row['vibration_rms_m_s2']>=cutoff]
    return cutoff,windows,rough


def rough_summary(rows):
    report={'windows':len(rows),
            'median_vibration_rms_m_s2':float(np.median([r['vibration_rms_m_s2'] for r in rows]))}
    for key in ('z_error_peak_to_peak_cm','detrended_peak_to_peak_cm'):
        l=np.array([row['lego_'+key] for row in rows])
        f=np.array([row['fastlio_'+key] for row in rows])
        report[key]={'lego_median_cm':float(np.median(l)),'fastlio_median_cm':float(np.median(f)),
                     'lego_p90_cm':float(np.percentile(l,90)),'fastlio_p90_cm':float(np.percentile(f,90)),
                     'fastlio_smaller_windows':int(np.sum(f<l))}
    return report


def horizontal_length(points,t):
    steps=np.linalg.norm(np.diff(points[:,:2],axis=0),axis=1)
    return float(steps[np.diff(t)<.62].sum())


def analyze(run, trial):
    folder=BAGS/f'mapping_2026-12-10_{run}'
    directory=trial/run
    m,bag,static=bag_data(folder)
    t0=m['starting_time']['nanoseconds_since_epoch']
    expected=next(x['message_count'] for x in m['topics_with_message_count']
                  if x['topic_metadata']['name']=='/rslidar_points_fairy')
    replay=json.loads((directory/'replay.json').read_text())
    assert expected==replay['counts']['read']
    shots=np.load(directory/'scan_times.npy')
    fast=np.genfromtxt(directory/'trajectory.csv',delimiter=',',names=True,
                       dtype=[('stamp_ns','i8')]+[(k,'f8') for k in ('x','y','z','qx','qy','qz','qw')])
    ft=fast['stamp_ns']
    assert np.all(np.diff(ft)>0)
    index,offset=nearest(shots[:,2],ft)
    assert np.max(abs(offset))<6_000_000 and len(np.unique(index))==len(index)
    assert len(ft)>=.985*replay['counts']['published'],(run,len(ft),replay)
    lego_t,lp,lr=series(bag['/aft_mapped_to_init'])
    ins_t,ip,_=series(bag['/odom_by_imu_gnss'])
    im=np.load(directory/'imu.npz')
    imu,acc,omega=im['stamp_ns'],im['acceleration'],im['angular_velocity']
    sid=shots[index,0]//1000
    pairs=np.flatnonzero(np.isin(lego_t//1000,sid))
    fast_indices=np.searchsorted(sid,lego_t[pairs]//1000)
    assert np.all(lego_t[pairs]//1000==sid[fast_indices])
    lego_stamp=lego_t[pairs]
    t=(lego_stamp-t0)*1e-9
    point_time_end=shots[index[fast_indices],2]
    t_eval=point_time_end
    ip_match,ins_valid=interpolate(t_eval,ins_t,ip,120_000_000)

    fast_p_all=np.column_stack([fast[k] for k in ('x','y','z')])
    fast_r_all=Rotation.from_quat(np.column_stack([fast[k] for k in ('qx','qy','qz','qw')]))
    base_imu_rot,base_imu_xyz=static['veh','imu_link']
    vehicle_origin_in_imu=base_imu_rot.inv().apply(-base_imu_xyz)
    fast_base=fast_p_all[fast_indices]+fast_r_all[fast_indices].apply(vehicle_origin_in_imu)
    r_m_vmap,p_m_vmap=static['map','vmap']
    _,p_vveh_veh=static['vveh','veh']
    lego_base=r_m_vmap.apply(lp[pairs]+lr[pairs].apply(p_vveh_veh))+p_m_vmap
    anchor0=t_eval[np.flatnonzero(ins_valid)[0]]
    stationary=(imu>=anchor0)&(imu<anchor0+1_500_000_000)
    gyro_p95=float(np.percentile(np.linalg.norm(omega[stationary],axis=1),95))
    std_acc=acc[stationary].std(axis=0)
    g=acc[stationary].mean(axis=0)
    assert stationary.sum()>90 and gyro_p95<.03 and np.max(std_acc)<.08,(run,gyro_p95,std_acc)
    unit_g=g/np.linalg.norm(g)
    axis=np.cross(unit_g,[0.,0.,1.])
    angle=np.arctan2(np.linalg.norm(axis),unit_g[2])
    leveling=Rotation.from_rotvec(axis/np.linalg.norm(axis)*angle)
    leveled=leveling.apply(fast_base)
    anchor=ins_valid & (t_eval>=anchor0) & (t_eval<anchor0+1_500_000_000)
    assert anchor.sum()>=3
    ref_variation=np.ptp(ip_match[anchor,:2],axis=0)
    assert np.linalg.norm(ref_variation)<.065,(run,ref_variation)
    lz=lego_base[:,2]-lego_base[anchor,2].mean()
    fz=leveled[:,2]-leveled[anchor,2].mean()
    fraw=fast_base[:,2]-fast_base[anchor,2].mean()
    iz=ip_match[:,2]-ip_match[anchor,2].mean()
    le=lz-iz
    fe=fz-iz

    # Score near outage recovery separately from normal vibration windows. This
    # does not realign or restart trajectories after a gap.
    discontinuities=list(replay['imu_gaps_over_50ms'])
    discontinuities.extend((stamp,stamp) for stamp,reason in replay['dropped']
                           if reason in ('invalid_native_time_span','incomplete_sweep','nonmonotonic_scan_start'))
    normal=np.array(ins_valid)
    for before,after in discontinuities:
        normal &= ~((t_eval>=before-150_000_000)&(t_eval<=after+500_000_000))
    steps=np.linalg.norm(np.diff(lego_base,axis=0),axis=1)
    jumps=np.flatnonzero((steps>.85)&(np.diff(t)<.62))+1
    for j in jumps:
        normal &= abs(t-t[j])>.6
    if np.count_nonzero(ins_valid)<.80*len(lego_t):
        raise RuntimeError(f'{run}: reference coverage too low for three-way run-level comparison')
    cutoff,windows,rough=rough_windows(run,t0,t[0],t[-1],t,le,fe,ip_match,normal,imu,acc,omega)
    all_range={}
    for name,mask in [('same_scan_with_ins',ins_valid),('continuous_windows_only',normal)]:
        all_range[name]={'frames':int(mask.sum()),'first':clock(t0,t[mask][0]),'last':clock(t0,t[mask][-1]),
                         'lego':metric(le[mask],t0,t[mask]),'fastlio':metric(fe[mask],t0,t[mask]),
                         'fastlio_raw':metric((fraw-iz)[mask],t0,t[mask])}
    floor=np.flatnonzero(ins_valid)
    quality={'raw_lidar_frames':expected,'fastlio_poses':len(ft),'fastlio_matched_end_stamps':len(index),
             'lego_poses':len(lego_t),'same_scan_pairs_before_ins_mask':len(t),
             'end_stamp_match_abs_error_max_ms':1e-6*float(np.max(abs(offset))),
             'raw_read_replay':replay,
             'leveling_degrees':float(np.rad2deg(angle)),
             'leveling_imu':{'samples':int(stationary.sum()),'gyro_p95_rad_s':gyro_p95,
                             'accel_std_m_s2':std_acc.tolist(),'reference_xy_max_delta_m':float(np.linalg.norm(ref_variation))}}
    report={'run':run,'quality':quality,'height_error':all_range,
            'continuous_xy_path_m':{'lego':horizontal_length(lego_base[floor],t[floor]),
                                    'fastlio':horizontal_length(leveled[floor],t[floor]),
                                    'ins':horizontal_length(ip_match[floor],t[floor])},
            'roughness_p75_m_s2':cutoff,'moving_continuous_2s_windows':len(windows),
            'roughest_quartile':rough_summary(rough),'rough_windows':rough}
    csv=np.column_stack([t,lz,fz,iz,ins_valid,normal])
    csv[~ins_valid,3]=np.nan
    np.savetxt(OUT/f'{run}_aligned_Z.csv',csv,delimiter=',',fmt='%.9f',
               header='elapsed_s,lego_z_m,fastlio_z_m,ins_z_m,valid_INS,continuous',comments='')
    return report,(t,lz,fz,iz,ins_valid,windows,rough,m['duration']['nanoseconds']*1e-9)


def draw(results):
    font='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name(),
                         'axes.unicode_minus':False,'axes.spines.top':False})
    fig,axes=plt.subplots(3,2,figsize=(12,9.2),layout='constrained')
    fig.suptitle('12 月 10 日上午三趟建图　真实逐点时间的 FAST-LIO2 对照',fontsize=16)
    for row,(r,(t,l,f,i,valid,_,rough,span)) in enumerate(results):
        a,b=axes[row]
        for pt, label, color in [(l,'LeGO-LOAM','#265a89'),(f,'FAST-LIO2','#bf512e'),(np.where(valid,i,np.nan),'INS/GNSS','#67765e')]:
            values=np.where(valid,pt,np.nan)
            a.plot(t,100*values,label=label,color=color,lw=1.35)
        for win in rough:
            b.axvspan(win['elapsed_s'],win['elapsed_s']+2,color='#bbbbbb',alpha=.28,lw=0)
        b.plot(t,100*np.where(valid,l-i,np.nan),color='#265a89',lw=1.4,label='LeGO − INS')
        b.plot(t,100*np.where(valid,f-i,np.nan),color='#bf512e',lw=1.4,label='FAST − INS')
        a.set_title(r['run']+' 相对高程')
        b.set_title('对 INS 的高程差 · 灰带为强振动窗口')
        for panel in (a,b):
            panel.set_xlim(0,span)
            panel.set_ylabel('Z（cm）')
            panel.grid(alpha=.22)
            panel.legend(frameon=False,fontsize=9,ncol=3,loc='upper right')
            if row==2:
                panel.set_xlabel('录包后时间（s）')
    fig.savefig(OUT/'three_bags_z_comparison.png',dpi=160)
    plt.close(fig)


def main():
    trial=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else OUT/'replay_data'
    results=[analyze(run,trial) for run in RUNS]
    reports=[r for r,_ in results]
    pool=[w for r in reports for w in r['rough_windows']]
    summary={'runs':reports,'all_rough_windows':rough_summary(pool),
             'method':{'point_time':'Recorded XYZIRT float64 absolute time, stable chronological sort, subtract frame minimum in float64, then convert relative seconds to float32. ROS scan header uses native minimum. No scan-row reconstruction.',
                       'gaps':'Reject scans with time span outside 65–130 ms, scan height below 1200, or missing/over-50 ms IMU coverage across the scan. Remaining IMU measurements are passed through without synthetic interpolation of missing samples. The estimation state remains continuous across gaps. Primary scores use shared scans and reference overlap; additionally score away from gaps and jumps.',
                       'alignment':'Match by identical raw lidar scan to microsecond precision. Both trajectories use the INS reference interpolated at the measured XYZIRT scan end, and no reference interpolation across gaps over 120 ms. Both heights zeroed by the same initial stationary window. FAST is gravity-leveled from IMU only, with recorded body lever arm. No subsequent height or trajectory fit.',
                       'rough_windows':'Rank moving continuous two-second windows per bag by high-pass IMU acceleration-magnitude RMS and take the top quarter; both methods use the same exact scans (LeGO backend cadence). Local Z jitter is peak-to-peak after subtracting the window linear trend on the error relative to INS/GNSS.',
                       'scope':'INS/GNSS is the common reference, with missing portions omitted. Results measure trajectory height, without surveyed map elevation or online computing guarantees.'}}
    (OUT/'report.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    draw(results)
    for r in reports:
        print(r['run'],r['quality']['fastlio_poses'],r['height_error'],r['roughest_quartile'])
    print(summary['all_rough_windows'])


if __name__=='__main__':
    main()
