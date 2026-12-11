import importlib.util,json,sqlite3
from pathlib import Path
import numpy as np,yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
OUT=Path(__file__).parent
spec=importlib.util.spec_from_file_location('cal','/home/shelter/.cache/scout-continuous-w2/analyze_c1_c4_bumpy.py')
cal=importlib.util.module_from_spec(spec);spec.loader.exec_module(cal)
def read(bag,name):
 meta=yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
 start=meta['starting_time']['nanoseconds_since_epoch']
 with sqlite3.connect(next(bag.glob('*.db3')).as_uri()+'?mode=ro',uri=True) as db:
  tid,typ=db.execute('SELECT id,type FROM topics WHERE name=?',(name,)).fetchone()
  cls=get_message(typ)
  return [(ts,deserialize_message(b,cls)) for ts,b in db.execute('SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp',(tid,))], start
results={}
for name,(folder,roi,win) in cal.SPECS.items():
 maps,start=read(Path('/home/shelter/data/bags')/folder,cal.GM)
 series=cal.series_height([((ts-start)/1e9,m) for ts,m in maps],roi)
 series=[row for row in series if win is None or win[0]<=row[0]<=win[1]]
 heights=cal.combine(series,'h_eff');maximum=np.array([max(x['h_eff'],default=-1) for _,x in series])
 rows=[]
 for dead,hard in [(0.06,0.15),(0.03,0.15),(0.03,0.18),(0.03,0.20)]:
  rows.append(dict(dead_m=dead,hard_m=hard,soft_pct=float(np.mean((heights>=dead)&(heights+1e-6<hard))*100),hard_frames=int(np.sum(maximum+1e-6>=hard)),frames=len(series)))
 results[name]=dict(roi=roi,window=win,height_p50_p95_p99_m=np.percentile(heights,[50,95,99]).tolist(),sweep=rows)
 print(name,rows,flush=True)
 if name=='curb':
  core=cal.series_height([((ts-start)/1e9,m) for ts,m in maps],(4.0,4.1,0.1,0.8))
  h=cal.combine(core,'h_eff')
  results['curb_core']=dict(roi=[4.0,4.1,0.1,0.8],frames=len(core),
    height_p50_p95_p99_m=np.percentile(h,[50,95,99]).tolist(),
    hard_cells_at_015=int(np.sum(h+1e-6>=.15)),
    note='The wider curb ROI includes nearby tall objects. Use this core ROI for the 7.5 cm curb itself.')
bag=Path('/home/shelter/data/bags/stage4_w2_flat_20261209_1030')
maps,start=read(bag,cal.GM)
tf,_=read(bag,'/tf')
ground,_=read(bag,'/all_lidars_preprocessed_ground_ros')
logs,_=read(bag,'/rosout')
pose_stamps=np.array(sorted(set(t.header.stamp.sec*10**9+t.header.stamp.nanosec for _,msg in tf for t in msg.transforms if t.child_frame_id=='veh')))
ground_stamps={m.header.stamp.sec*10**9+m.header.stamp.nanosec for _,m in ground}
def ns(s):return s.sec*10**9+s.nanosec
records=[]
for recv,m in maps:
 st=ns(m.header.stamp);t=(recv-start)/1e9
 if not 1.2<=t<57.98:continue
 records.append(dict(t=t,age=(recv-st)/1e9,exact_pose=bool(np.any(abs(pose_stamps-st)<=2000)),ground=st in ground_stamps))
odom,_=read(bag,'/odom_by_imu_gnss')
ts=np.array([(t-start)/1e9 for t,_ in odom]);pos=np.array([[m.pose.pose.position.x,m.pose.pose.position.y] for _,m in odom])
travel={}
for seconds in [8,10,12]:
 vals=[]
 for t in np.arange(26,29,.1):
  p=np.array([np.interp(t,ts,pos[:,i]) for i in range(2)])
  old=np.array([np.interp(t-seconds,ts,pos[:,i]) for i in range(2)])
  vals.append(float(np.linalg.norm(p-old)))
 travel[str(seconds)]=dict(min_m=min(vals),median_m=float(np.median(vals)),max_m=max(vals))
tf_logs=[dict(t=(t-start)/1e9,text=m.msg) for t,m in logs if 'Terrain prior TF:' in m.msg and 1.2<=(t-start)/1e9<57.98]
results['flat_timing']=dict(map_frames=len(records),map_age_p50_p95_max_s=np.percentile([r['age'] for r in records],[50,95,100]).tolist(),map_age_over_0p2=sum(r['age']>.2 for r in records),exact_ndt_stamp=sum(r['exact_pose'] for r in records),ground_stamp_match=sum(r['ground'] for r in records),tf_logs=tf_logs,travel_in_prior_window=travel)
(OUT/'recordings_review.json').write_text(json.dumps(results,indent=2))
print(results['flat_timing'],flush=True)
