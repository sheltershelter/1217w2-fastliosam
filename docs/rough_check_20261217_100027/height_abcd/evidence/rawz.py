import numpy as np,sqlite3,json,sys,glob,os
r=[]
for f in sorted(glob.glob('bags/field_20261217_100027/*.db3'),key=lambda f:int(f.split('_')[-1][:-4])):
 c=sqlite3.connect('file:'+f+'?mode=ro&immutable=1',uri=True)
 for d, in c.execute("select data from messages where topic_id=(select id from topics where name='/ins/raw')"):
  if not b'MSG_SYS_STATE' in d[:120]:continue
  j=json.loads(d[8:].rstrip(b'\0'));v=j['fields'];r.append([j['ts']]+[v[h] for h in 'HEIGHT HEIGHT_STD_DEV VELOCITY_EAST VELOCITY_NORTH VELOCITY_DOWN BODY_ACCELERATION_X BODY_ACCELERATION_Y BODY_ACCELERATION_Z ROLL PITCH'.split()])
 c.close()
r=np.array(r);np.save(os.environ['W']+'/rawz.npy',r);print(r.shape,np.percentile(r[:,2],[0,50,95,100]))
