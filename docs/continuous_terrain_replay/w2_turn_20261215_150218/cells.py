from split import *
from analyze import *
from scipy.spatial.transform import Rotation
d=read(tag)
tf={ns(v):v.transform for rx,m in d['/tf'] for v in m.transforms if v.child_frame_id=='veh'}
def pose(t):
 tr=tf[t];q=tr.rotation;p=tr.translation
 return Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix(),np.array([p.x,p.y,p.z])
def world(t,xy):
 R,p=pose(t)
 return xy@R[:2,:2].T+p[:2]-.1225*R[:2,2]
