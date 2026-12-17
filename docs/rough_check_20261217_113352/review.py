from data import *
from pathlib import Path
import csv
g=np.load('processed_map.npz')['grid']
l=np.load('terrain7/layers.npz')
v=g[j,i]
hard=np.load('terrain9/vote.npz')['hard'];pos=l['pos_obs'];neg=l['neg_obs'];sl=l['slope']
print('keyframe trajectory',len(t),'metres',ss[-1])
with open('route.csv','w') as f:
 writer=csv.writer(f);writer.writerow(['s_m','x','y','cost','hard_source','positive','negative','slope_deg'])
 for q in range(0,len(ss),5):
  ix=(j[q],i[q])
  writer.writerow([round(ss[q],2),*xy[q,:2].round(3),v[q],int(hard[ix]),int(pos[ix]),int(neg[ix]),round(sl[ix],2)])
for b in [(0,100),(100,200),(200,300),(300,405)]:
 k=(ss>=b[0])&(ss<b[1])&(v==100)
 print(b,k.sum(),round(100*k.sum()/((ss>=b[0])&(ss<b[1])).sum(),3),[(name,int(a1[j[k],i[k]].sum())) for name,a1 in [('positive',pos),('negative',neg),('slope',sl>16),('inflation',~hard)]])
