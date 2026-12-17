import numpy as np,matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from scipy.spatial.transform import Rotation
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False})
colors=['#d7dfe6','#fdfcf6','#bae4ce','#ffce68','#ef7742','#842541']
labels=['未知','零代价','1–30','31–60','61–98','硬障碍 99–100']
for tag,folder,src in [('A','','../offline'),('B','B/','../height_abcd/B')]:
 t=np.loadtxt(src+'/keyframe_pose.txt')
 path=(t[:,1:4]+Rotation.from_euler('xyz',t[:,4:]).apply([.1273,0,-.2511666667]))[:,:2]
 s=np.r_[0,np.linalg.norm(np.diff(path,axis=0),axis=1).cumsum()]
 ss=np.arange(.01,s[-1],.02)
 xy=np.array([np.interp(ss,s,u) for u in path.T]).T
 for name in ['global_occupancy_grid_map','processed_map']:
  m=np.load(folder+name+'.npz');a=m['grid'];r=float(m['res']);x,y=m['xy'];h,w=a.shape
  i,j=np.floor((xy-[x,y])/r).astype(int).T
  assert min(i)>=0 and max(i)<w and min(j)>=0 and max(j)<h
  v=a[j,i];hard=v>=99
  cuts=np.flatnonzero(np.diff(np.r_[False,hard,False])).reshape(-1,2)
  print(tag,name,a.shape,r,x,y,s[-1], 'unknown',sum(v<0)*.02,'hard',sum(hard)*.02,'fraction',hard.mean(),'100',sum(v==100)*.02)
  for l,b in sorted(cuts,key=lambda z:z[0]-z[1])[:3]:print(round((b-l)*.02,2),xy[l],xy[b-1])
  if name!='processed_map':continue
  fig,ax=plt.subplots(figsize=(14,8))
  ax.imshow(a,origin='lower',extent=[x,x+w*r,y,y+h*r],cmap=mpl.colors.ListedColormap(colors),norm=mpl.colors.BoundaryNorm([-1,0,1,31,61,99,101],6),interpolation='nearest')
  ax.plot(*path.T,c='#0062bd',lw=1.3,label='关键帧车体中心线')
  ax.scatter(*xy[hard].T,s=6,c='#ff164b',label='轨迹落入硬障碍',zorder=3)
  for u,lab,c in [(0,'起点','#005f48'),(-1,'终点','#242036')]:
   ax.scatter(*path[u],c=c,s=52,edgecolor='white',zorder=4)
   ax.annotate(lab,path[u],xytext=(4,-16),textcoords='offset points',bbox=dict(fc='white',ec='none',alpha=.85))
  ax.set(xlim=(-12,133),ylim=(-10,74),xlabel='map X (m)',ylabel='map Y (m)')
  ax.set_title('W2  全局规划代价图    /processed_map     |     '+('A   原始离线图' if tag=='A' else 'B   高程校正实验图')+'     |     2026-12-17   10:00:27',loc='left',fontsize=16,pad=13)
  ax.legend(handles=[Patch(color=c,label=l) for c,l in zip(colors,labels)]+ax.get_legend_handles_labels()[0],ncol=8,loc='upper center',bbox_to_anchor=(.5,-.08),frameon=False,fontsize=10)
  fig.savefig(folder+'route.png',dpi=165,bbox_inches='tight')
  ax.set(xlim=(x,x+w*r),ylim=(y,y+h*r));fig.savefig(folder+"full.png",dpi=190,bbox_inches="tight")
