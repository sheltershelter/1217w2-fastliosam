from data import *
import sqlite3,yaml
from pathlib import Path
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
p=Path.home()/'data/bags/field_20261217_100027'
traj=np.loadtxt(src+'/trajectory_map.csv',skiprows=1,delimiter=',')
hits=np.zeros(a.size,int); flat=hits.copy();n=0
for part in yaml.safe_load((p/'metadata.yaml').read_text())['rosbag2_bagfile_information']['relative_file_paths']:
 c=sqlite3.connect((p/part).as_uri()+'?mode=ro&immutable=1',uri=True)
 for d, in c.execute("select data from messages where topic_id in (select id from topics where name='/rslidar_points_fairy') and id in (select id from (select id,row_number() over(order by id) as rn from messages where topic_id in (select id from topics where name='/rslidar_points_fairy')) where rn%5=0)"):
  msg=deserialize_message(d,PointCloud2);ts=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9+.05
  if ts<1797472827+174 or ts>1797472827+595:continue
  u=traj[np.argmin(abs(traj[:,0]-ts))]
  if abs(ts-u[0])>.08:continue
  if not n:print(msg.fields,flush=True)
  n+=1
  pts=np.ndarray((msg.width*msg.height,3),dtype='<f4',buffer=msg.data,strides=(msg.point_step,4))
  q=np.hypot(pts[:,0],pts[:,1]);pts=pts[(q>1.1)&(q<9)&np.isfinite(pts[:,2])]
  xx,yy,zz=(Rotation.from_quat(u[4:]).apply(pts+[.1243,0,.3013333333])+u[1:4]).T
  ids=((yy-y)/r).astype(int)*w+((xx-x)/r).astype(int)
  ix=np.lexsort((zz,ids));v=zz[ix];keys,first,num=np.unique(ids[ix],return_index=True,return_counts=True)
  spread=v[first+num-1]-v[first]
  hits[keys[(num>=4)&(spread>=.15)&(spread<.8)]]+=1
  flat[keys[(num>=4)&(spread<.07)]]+=1
print(n);np.savez('scans.npz',hits=hits.reshape(a.shape),flat=flat.reshape(a.shape),n=n)
