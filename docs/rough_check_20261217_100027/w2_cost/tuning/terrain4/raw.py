from data import *
from pathlib import Path
import sqlite3,yaml
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from scipy.spatial.transform import Slerp
p=Path.home()/'data/bags/field_20261217_100027'
tr=np.loadtxt(src+'/trajectory_map.csv',skiprows=1,delimiter=',')
rot=Slerp(tr[:,0],Rotation.from_quat(tr[:,4:]))
cnt=0
obs=[];cells=np.genfromtxt("terrain4/descent.csv",delimiter=",",skip_header=1);target=((cells[:,1]-y)/r).astype(int)*w+((cells[:,0]-x)/r).astype(int);mask4=np.zeros(a.size,bool);mask4[target]=True
for k,part in enumerate(yaml.safe_load((p/'metadata.yaml').read_text())['rosbag2_bagfile_information']['relative_file_paths']):
 db=sqlite3.connect((p/part).as_uri()+'?mode=ro&immutable=1',uri=True)
 blocks=[]
 for rn,d in enumerate(db.execute("select data from messages where topic_id in (select id from topics where name='/rslidar_points_fairy') order by id"),1):
  msg=deserialize_message(d[0],PointCloud2)
  ts=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
  if not 470<ts-1797472827.2046<610:continue
  assert msg.point_step==26
  pts=np.frombuffer(msg.data,dtype=[('xyz','<f4',3),('other','V6'),('time','<f8')])
  xyz=pts['xyz'];ds=np.hypot(xyz[:,0],xyz[:,1]);dt=pts['time']-ts
  mask=(ds>1.1)&(ds<35)&np.isfinite(xyz[:,2])&(dt>=-.001)&(dt<.11)
  bins=np.rint(dt[mask]*200).astype(int)
  times=ts+np.arange(24)*.005
  mats=rot(times).as_matrix()
  pos=np.stack([np.interp(times,tr[:,0],v) for v in tr[:,1:4].T],axis=1)
  xx,yy,zz=(np.einsum('ijk,ik->ij',mats[bins],xyz[mask]+[.1243,0,.3013333333])+pos[bins]).T
  ids=((yy-y)/r).astype(int)*w+((xx-x)/r).astype(int)
  sel=mask4[ids]
  obs.append(np.array([ids[sel],zz[sel],ds[mask][sel],np.full(sel.sum(),ts-tr[0,0])]))
  cnt+=1
ids,z,ds,ts=np.concatenate(obs,axis=1)
g=np.load('terrain4/planes.npz')['plane'][:,:,2].ravel()[ids.astype(int)]
np.savez_compressed('terrain4/returns.npz',ids=ids,z=z,dist=ds,t=ts,dz=z-g)
print(cnt,len(ids))
for d in [9,15,25,35]:
 flag=(ds<d)&(g-z>=.15)&np.isin(ids,target[cells[:,2]>=.25])
 print(d,flag.sum(),len(np.unique(ids[flag])),np.percentile(ds[flag],[10,50,90]) if flag.any() else '-')
