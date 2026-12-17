from data import *
from pathlib import Path
import sqlite3,yaml
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from scipy.spatial.transform import Slerp
p=Path.home()/'data/bags/field_20261217_123204'
tr=np.loadtxt(src+'/trajectory_map.csv',skiprows=1,delimiter=',')
rot=Slerp(tr[:,0],Rotation.from_quat(tr[:,4:]))
cnt=0
for k,part in enumerate(yaml.safe_load((p/'metadata.yaml').read_text())['rosbag2_bagfile_information']['relative_file_paths']):
 db=sqlite3.connect((p/part).as_uri()+'?mode=ro&immutable=1',uri=True)
 blocks=[]
 for rn,d in enumerate(db.execute("select data from messages where topic_id in (select id from topics where name='/rslidar_points_fairy') order by id"),1):
  msg=deserialize_message(d[0],PointCloud2)
  ts=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
  if ts<tr[0,0] or ts+.115>tr[-1,0]:continue
  assert msg.point_step==26
  pts=np.frombuffer(msg.data,dtype=[('xyz','<f4',3),('other','V6'),('time','<f8')])
  xyz=pts['xyz'];ds=np.hypot(xyz[:,0],xyz[:,1]);dt=pts['time']-ts
  mask=(ds>1.1)&(ds<9)&np.isfinite(xyz[:,2])&(dt>=-.001)&(dt<.11)
  bins=np.rint(dt[mask]*200).astype(int)
  times=ts+np.arange(24)*.005
  mats=rot(times).as_matrix()
  pos=np.stack([np.interp(times,tr[:,0],v) for v in tr[:,1:4].T],axis=1)
  xx,yy,zz=(np.einsum('ijk,ik->ij',mats[bins],xyz[mask]+[.1243,0,.3013333333])+pos[bins]).T
  ids=((yy-y)/r).astype(int)*w+((xx-x)/r).astype(int)
  ds=ds[mask]
  # per cell and frame, equalize point density
  assert ids.min()>=0 and ids.max()<a.size
  order=np.lexsort((zz,ids));v=zz[order]
  keys,f,n=np.unique(ids[order],return_index=True,return_counts=True)
  midx=f+n//2
  yaw=rot(ts+.05).as_euler('xyz')[2]
  dx=x+(keys%w+.5)*r-pos[10,0];dy=y+(keys//w+.5)*r-pos[10,1]
  vx=dx*np.cos(yaw)+dy*np.sin(yaw)-.1273;vy=dy*np.cos(yaw)-dx*np.sin(yaw)
  blocks.append(np.array([keys,ds[order[midx]],v[f],v[midx],v[f+n-1],v[f+np.maximum(n-2,0)],n,vx,vy,np.full(len(f),cnt)],dtype='f4'))
  cnt+=1
 if blocks:np.save('terrain6/near%d.npy'%k,np.concatenate(blocks,axis=1))
 print(k,cnt,flush=True)
