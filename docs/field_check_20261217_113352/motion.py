import sqlite3,glob,numpy as np,cv2,concurrent.futures
from scipy.integrate import cumulative_trapezoid
from sensor_msgs.msg import CompressedImage
from rclpy.serialization import deserialize_message
cv2.setNumThreads(1)
t=1797478432.500868805
r=np.load('field.npz')['rawstate'];u=r[:,0]-t;w=cumulative_trapezoid(r[:,14:17],u,axis=0,initial=0)
def process(start):
 c=sqlite3.connect('file:'+glob.glob('/home/shelter/data/bags/camera_20261217_113120/*.db3')[0]+'?mode=ro&immutable=1',uri=True)
 window=cv2.createHanningWindow((240,192),cv2.CV_32F);prev=None;res=[]
 for d, in c.execute("select data from messages where topic_id=(select id from topics where name like '%compressed') and timestamp between ? and ? order by timestamp",(int((t+start)*1e9),int((t+start+10)*1e9))):
  m=deserialize_message(d,CompressedImage);s=m.header.stamp.sec+m.header.stamp.nanosec*1e-9-t
  img=cv2.imdecode(np.frombuffer(m.data,'u1'),cv2.IMREAD_REDUCED_GRAYSCALE_8).astype('f')
  if prev is not None:
   (dx,dy),quality=cv2.phaseCorrelate(prev.copy(),img.copy(),window)
   if quality>.18 and s-last<.09 and abs(dy)<14:res.append((last,s,-dy/(s-last)/243))
  last=s;prev=img
 a,b,y=np.array(res).T
 def score(delta):
  v=np.array([(np.interp(b+delta,u,q)-np.interp(a+delta,u,q))/(b-a) for q in w.T]).T
  return np.corrcoef(v[:,1],y)[0,1]
 shifts=np.arange(-200,201,2);scores=np.array([score(z*.001) for z in shifts]);j=abs(scores).argmax()
 return start,len(a),shifts[j],round(scores[j],3),round(score(0),3)
with concurrent.futures.ThreadPoolExecutor(6) as ex:
 for row in ex.map(process,[28,66,114,146,183,213,264,305,355,400,461,514]):print(*row,flush=True)
