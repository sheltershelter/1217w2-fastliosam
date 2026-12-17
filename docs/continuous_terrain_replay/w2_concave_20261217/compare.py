"""Fixed pose sensitivity on offline global maps, not a controller replay."""
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

docs = Path(__file__).resolve().parents[2]
first = docs / 'rough_check_20261217_100027'
runs = Path.home() / 'fastlio_dynamic/runs'
inputs = [
    ('100027', first/'height_abcd/B', first/'w2_cost/tuning/terrain9/vref_verified.npz'),
    ('113352', runs/'map-20261217-120908-6xvklpft/RESULTS/KEY_FRAMES',
     docs/'rough_check_20261217_113352/processed_map.npz'),
    ('123204', runs/'map-20261217-124713-67yy6pc7/RESULTS/KEY_FRAMES',
     docs/'rough_check_20261217_123204/aligned/processed_map.npz'),
]

def sample(folder, filename):
    t = np.loadtxt(folder/'keyframe_pose.txt')
    p = t[:,1:4] + Rotation.from_euler('xyz',t[:,4:]).apply([.1273,0,-.2511666667])
    s = np.r_[0,np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1).cumsum()]
    stations = np.arange(.05,s[-1],.1)
    x,y,yaw = [np.interp(stations,s,u) for u in (p[:,0],p[:,1],np.unwrap(t[:,6]))]
    m = np.load(filename)
    grid, origin, res = m['grid'],m['xy'],float(m['res'])
    assert abs(res-.2)<1e-6
    x,y = x[:,None]-origin[0],y[:,None]-origin[1]
    di,dj = np.mgrid[-4:5,-4:5].reshape(2,-1)
    i,j = np.floor(x/res).astype(int)+di,np.floor(y/res).astype(int)+dj
    assert i.min()>=0 and j.min()>=0 and i.max()<grid.shape[1] and j.max()<grid.shape[0]
    mask = np.zeros(i.shape,bool)
    for offset in [-.12,0,.325]:
        dx = abs((i+.5)*res-x-offset*np.cos(yaw[:,None]))-res/2
        dy = abs((j+.5)*res-y-offset*np.sin(yaw[:,None]))-res/2
        mask |= np.maximum(dx,0)**2+np.maximum(dy,0)**2 <= .30**2
    cost = grid[j,i].astype(int)
    valid = ~((cost>=99)&mask).any(axis=1)
    known = mask & (cost>=0)
    valid &= known.any(axis=1)
    unknown = 1-known.sum(axis=1)/mask.sum(axis=1)
    tail = (known.sum(axis=1)+4)//5
    ranked = np.sort(np.where(known,cost,0),axis=1)[:,::-1]
    risk = (ranked*(np.arange(i.shape[1])<tail[:,None])).sum(axis=1)/np.maximum(tail,1)/98
    return len(stations),risk[valid],unknown[valid]

if __name__ == "__main__":
    for name,folder,filename in inputs:
        n,r,u = sample(folder,filename)
        print(name,'usable/total',len(r),n,'risk P10/50/90',np.percentile(r,[10,50,90]).round(4),
              'risk>=.7',sum(r>=.7),'partial unknown',sum(u>0))
        for lam in [0,.25,.5,1]:
            cap = .8*(1-.85*(r-lam*r*(1-r)))
            v = np.minimum(cap,cap+np.minimum(u/.25,1)*(.3-cap))
            if lam==0:
                baseline = v
            print(lam,'mean, median, mean gain, max gain',np.round([v.mean(),np.median(v),
                  (v-baseline).mean(),(v-baseline).max()],5))
