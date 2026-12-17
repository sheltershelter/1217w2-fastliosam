from data import *
from pathlib import Path
from scipy.spatial import cKDTree
root=Path('terrain8')
l=np.load('terrain7/layers.npz')
ctx=np.load(root/'context.npz')
print('start',[(z,u[428,605]) for z,u in [(z,l[z]) for z in ['pos_obs','neg_obs','slope','hard']]+[(z,ctx[z]) for z in ['rear','other']]])
base=l['hard']
for name in ['low15','pit16']:
 b=np.load(root/(name+'.npz'))['hard']&~base
 jy,ix=np.where(b)
 coords=np.c_[x+(ix+.5)*r,y+(jy+.5)*r]
 out=np.c_[coords,cKDTree(xy[:,:2]).query(coords)[0],l['slope'][b],ctx['pos'][b],ctx['neg'][b],ctx['rear'][b],ctx['other'][b]]
 np.savetxt(root/(name+'.csv'),out,delimiter=',',header='x,y,dist_to_recorded_centerline,slope_deg,audit_pos,audit_neg,rear,other',comments='',fmt='%.3f')
 print(name,out[:,4:].sum(0),out[:,2].min())
print('name success length minDist invalid meanRough_mm meanSlope_deg')
import csv
output=open(root/"segments.csv","w")
writer=csv.writer(output)
writer.writerow(["case","start","end","len","dist","rough_mm","p95_rough_mm","p95_slope_deg"])
for f in sorted(root.glob('*_verified.npz')):
 name=f.name.split('_')[0]
 pan=np.load(root/(name+'.npz'));g=pan['grid']
 assert np.array_equal(g,np.load(f)['grid'])
 jy,ix=np.where(pan['hard'])
 tree=cKDTree(np.c_[x+(ix+.5)*r,y+(jy+.5)*r])
 pts=[];length=0
 for p in root.glob(name+'_*.npy'):
  v=np.load(p)
  ds=np.r_[0,np.linalg.norm(np.diff(v,axis=0),axis=1).cumsum()]
  length+=ds[-1]
  pts.append(np.stack([np.interp(np.r_[np.arange(0,ds[-1],.02),ds[-1]],ds,q) for q in v.T],1))
  cx,cy=np.floor((pts[-1]-[x,y])/r).astype(int).T
  rms=l["roughness"][cy,cx]*1000
  writer.writerow([*p.stem.split("_"),*[round(z,3) for z in (ds[-1],tree.query(pts[-1])[0].min(),np.mean(rms),np.percentile(rms,95),np.percentile(l["slope"][cy,cx],95))]])
 cloud=np.vstack(pts)
 ix,jy=np.floor((cloud-[x,y])/r).astype(int).T
 vv=g[jy,ix]
 print(name,len(pts),round(length,2),round(tree.query(cloud)[0].min(),3),sum((vv<0)|(vv>=99)),round(np.nanmean(l['roughness'][jy,ix])*1000,2),round(np.nanmean(l['slope'][jy,ix]),2))
output.close()
