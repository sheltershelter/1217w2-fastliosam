"""Offline scan-to-scan point-to-plane ICP, independent of the localization map.
Uses cycle stamps from analyze.py and IMU orientation for initialization and deskew.
"""
from analyze import *
import csv
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp
from scipy.spatial import cKDTree
home=Path(__file__).resolve().parent
cycles=list(csv.DictReader(open(home/'cycles.csv')))
pairs=[]
for k in range(1,7):
    rows=[r for r in cycles if int(r['goal'])==k]
    pairs.append([int(r['scan_ns'])*1e-9 for r in [rows[0],rows[-1]]])
scans={}
imu=[]
for f in sorted(Path('bags/W2_navigation_20261214_141441').glob('*.db3')):
    db=sqlite3.connect(f.resolve().as_uri()+'?mode=ro',uri=True)
    for name in ['/imu/raw_data','/rslidar_points_fairy']:
        idx,typ=db.execute('select id,type from topics where name=?',(name,)).fetchone()
        ty=get_message(typ)
        for rx,arr in db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(idx,)):
            if 'imu' in name:
                m=deserialize_message(arr,ty);q=m.orientation
                imu.append([ts(m.header.stamp),q.x,q.y,q.z,q.w])
            else:
                if np.min(abs(np.array(pairs)-rx/1e9))>0.4:continue
                m=deserialize_message(arr,ty)
                t=ts(m.header.stamp)
                key=min(np.ravel(pairs),key=lambda x:abs(t-x))
                if abs(key-t)<2e-6: scans[key]=m
    db.close()
assert len(scans)==12
imu=np.array(imu)
times,idx=np.unique(imu[:,0],return_index=True)
att=Slerp(times,R.from_quat(imu[idx,1:]))
def cloud(t,correct):
    m=scans[t]
    assert m.point_step==26
    p=np.ndarray((m.width*m.height,3),'<f4',m.data,strides=(26,4)).astype(float)
    tm=np.ndarray((len(p),),'<f8',m.data,offset=18,strides=(26,))
    mask=np.isfinite(p).all(axis=1)&(np.linalg.norm(p,axis=1)<22)&(np.linalg.norm(p,axis=1)>3)
    p=p[mask]+[-.003,0,.5525]
    if correct:
        unique,ind=np.unique(tm[mask],return_inverse=True)
        rots=(att(t).inv()*att(unique)).as_matrix()
        p=np.einsum('ijk,ik->ij',rots[ind],p)
    return p
def fit(p,q,rot):
    tree=cKDTree(p)
    v=p[tree.query(p,k=14)[1]]
    v-=v.mean(axis=1,keepdims=True)
    ev,vec=np.linalg.eigh(v.transpose(0,2,1)@v)
    normals=vec[:,:,0]
    good=(ev[:,0]<.12*ev[:,1])&(ev[:,1]>.025*ev[:,2])&(ev[:,2]<4)
    trans=np.zeros(3)
    for i in range(16):
        moving=q@rot.T+trans
        dist,idx=tree.query(moving)
        ok=(dist<(.30 if i<4 else .18))&good[idx]
        a=moving[ok]; b=p[idx[ok]]; n=normals[idx[ok]]
        e=np.sum((b-a)*n,axis=1)
        mat=np.column_stack([np.cross(a,n),n])
        w=1/np.sqrt(1+(e/.025)**2)
        step=np.linalg.lstsq(mat*w[:,None],e*w,rcond=None)[0]
        inc=R.from_rotvec(step[:3]).as_matrix()
        rot=inc@rot;trans=inc@trans+step[3:]
        if np.linalg.norm(step)<1.e-5:break
    return dict(xy_cm=round(float(np.linalg.norm(trans[:2])*100),3),
                delta_cm=(trans*100).round(3).tolist(),yaw_deg=round(float(R.from_matrix(rot).as_euler('xyz',degrees=True)[2]),3),
                matched=int(len(e)),median_plane_mm=round(float(np.median(abs(e))*1000),3))
out=[]
for a,b in pairs:
    rot=(att(a).inv()*att(b)).as_matrix()
    r={}
    for deskew in [False,True]:
        p=cloud(a,deskew);q=cloud(b,deskew)
        r['deskew' if deskew else 'raw']=fit(p,q,rot)
        if deskew:
            r['deskew_gt6m']=fit(p[np.linalg.norm(p,axis=1)>6],q[np.linalg.norm(q,axis=1)>6],rot)
    print(r,flush=True)
    out.append(r)
(home/'scan_check.json').write_text(json.dumps(out,indent=2)+'\n')
