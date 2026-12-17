import yaml,json,sqlite3,struct,cv2,numpy as np,sys,concurrent.futures,collections
from pathlib import Path
from rclpy.serialization import deserialize_message as unpack
from sensor_msgs.msg import PointCloud2,CameraInfo,CompressedImage
cv2.setNumThreads(1)
pool=concurrent.futures.ThreadPoolExecutor(7)
def image(d):
 m=unpack(d,CompressedImage);a=np.frombuffer(m.data,'u1')
 q=cv2.imdecode(a,cv2.IMREAD_GRAYSCALE)
 return (len(a),int(a[0]==255 and a[1]==216 and a[-2]==255 and a[-1]==217),*(q.shape if q is not None else (0,0)))
p=Path.home()/'data/bags'/sys.argv[1]
meta=yaml.safe_load((p/'metadata.yaml').read_text())['rosbag2_bagfile_information']
def stamp(d):
 s,n=struct.unpack_from('<iI',d,4);return s*1000000000+n
data=collections.defaultdict(list);imgs=[];raw=[];status=[];std=[];pts=[];info=collections.Counter();top=collections.Counter()
for part in meta['relative_file_paths']:
 c=sqlite3.connect((p/part).as_uri()+'?mode=ro&immutable=1',uri=True)
 names=dict(c.execute('select id,name from topics'))
 for tid,b,d in c.execute('select topic_id,timestamp,data from messages order by id'):
  name=names[tid];top[name]+=1
  if name=='/ins/raw':
   j=json.loads(d[8:].rstrip(b'\0'));v=j['fields'];ts=j['ts'];s=round(ts*1e9)
   if j['msg']=='MSG_SYS_STATE':
    raw.append([ts,b/1e9]+[v.get(key,np.nan) for key in 'SYSTEM_STATUS FILTER_STATUS FILTER_UPDATE_STATUS LATITUDE_STD_DEV LONGITUDE_STD_DEV HEIGHT_STD_DEV LATITUDE LONGITUDE HEIGHT BODY_ACCELERATION_X BODY_ACCELERATION_Y BODY_ACCELERATION_Z ANGULAR_VELOCITY_X ANGULAR_VELOCITY_Y ANGULAR_VELOCITY_Z ROLL PITCH HEADING VELOCITY_NORTH VELOCITY_EAST VELOCITY_DOWN UNIX_TIME MICROSECONDS'.split()])
   elif j['msg']=='MSG_STATUS':status.append([ts,v['FILTER_STATUS']])
   elif j['msg']=='MSG_EULER_ORIEN_STD_DEV':std.append([ts,v['HEADING_STD_DEV']])
  else:s=stamp(d)
  data[name.split('/')[-1]].append((s,b))
  if name.endswith('compressed'):
   if len(imgs)>60:imgs[-60].result()
   imgs.append(pool.submit(image,d))
  elif name.endswith('camera_info'):
   m=unpack(d,CameraInfo);info[(m.width,m.height,tuple(m.k),m.header.frame_id)]+=1
  elif name.endswith('fairy'):
   m=unpack(d,PointCloud2);fmt={f.name:(f.offset,f.datatype) for f in m.fields}
   assert {k:v[1] for k,v in fmt.items()}==dict(x=7,y=7,z=7,intensity=7,ring=4,timestamp=8)
   assert len(m.data)==m.row_step*m.height
   a=np.ndarray((m.height,m.width),'<f8',m.data,fmt['timestamp'][0],(m.row_step,m.point_step))
   pts.append([a.size,np.isfinite(a).sum(),np.nanmin(a),np.nanmax(a)])
 c.close()
 print(part,top,flush=True)
for q in meta['topics_with_message_count']:assert top[q['topic_metadata']['name']]==q['message_count']
print('metadata OK',info.most_common(2))
np.savez(p.name.split('_')[0]+'.npz',**data,rawstate=raw,status=status,std=std,pts=pts,img=[f.result() for f in imgs])
