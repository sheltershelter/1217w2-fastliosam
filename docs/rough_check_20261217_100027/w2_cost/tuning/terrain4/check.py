exec(open('terrain4/diagnose.py').read().split("print('x y")[0])
from pathlib import Path
obs=[]
for b in [*Path('terrain2').glob('block*.npy'),*Path('terrain2').glob('check*.npy')]:
 v=np.load(b);obs.append(v[:,np.isin(v[0].astype(int),cells)])
ids,mn,mx,l,u,_,ts=np.concatenate(obs,axis=1);ids=ids.astype(int)
g=p['plane'][:,:,2].ravel()[ids]
import csv
with open('terrain4/descent.csv','w') as f:
 out=csv.writer(f);out.writerow(['x','y','pcd_down_m','pcd_second_down_m','pcd_up_m','frames','min_below_15cm','second_below_15cm','low_span_s','second_above_15cm'])
 for n in cells:
  z=ids==n;left=ts[z&(g-l>.15)]
  out.writerow([round(x+(n%w+.5)*r,3),round(y+(n//w+.5)*r,3),*[round(p[k].flat[n],3) for k in ['down','down2','up']],z.sum(),sum(z&(g-mn>.15)),len(left),round(np.ptp(left),2) if len(left) else 0,sum(z&(u-g>.15))])
q=np.genfromtxt('terrain4/descent.csv',delimiter=',',skip_header=1)
for sel in [q[:,2]>=.25,q[:,2]>=.15,q[:,2]>-10]:
 a1=q[sel];print(len(a1),sum(a1[:,6]==0),sum(a1[:,7]>0),sum(a1[:,8]>=1.5),sum(a1[:,9]>0))
print(q[q[:,2]>.49])
