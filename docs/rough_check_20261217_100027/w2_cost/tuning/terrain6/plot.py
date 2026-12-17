from data import *
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.lines import Line2D
from pathlib import Path
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False})
root=Path('terrain6')
L=np.load(root/'layers.npz')
g=np.load(root/'trial_verified.npz')['grid']
assert np.array_equal(g,np.load(root/'trial.npz')['grid'])
fig,axes=plt.subplots(1,2,figsize=(14,6),gridspec_kw={'width_ratios':[2.6,1]})
colors=['#d8dfe5','#fbfcf6','#c7e7d7','#ffcc70','#81324a']
z=np.select([g<0,g>=99,g>=55,g>=15],[0,4,3,2],1)
for ax,box,title in zip(axes,[(-6,127,-6,70),(32,40,41,53)],['第六轮独立分层   |   0.20 m 膨胀，规划器净空 0.50 m','陡坡与坡底']):
 ax.imshow(z,origin='lower',extent=[x,x+w*r,y,y+h*r],interpolation='nearest',cmap=mpl.colors.ListedColormap(colors),vmin=0,vmax=4)
 ax.plot(*path[:,:2].T,lw=1.5,color='#0b408c')
 for st,en in zip([0,45,100,145,195,228,233,242,255],[45,100,145,195,228,233,242,255,279]):
  p=root/f'trial_{st}_{en}.npy'
  if p.exists():ax.plot(*np.load(p).T,color='#00a686',lw=2)
  else:ax.scatter(*xy[st*50,:2],marker='x',s=90,c='#d52329',lw=2,zorder=5)
 ax.axis(box);ax.set_title(title,loc='left',fontsize=14);ax.set_xlabel('map X (m)');ax.set_ylabel('map Y (m)')
fig.legend(handles=[Patch(color=c,label=l) for c,l in zip(colors,['未知','0–14','15–54','55–95','硬区'])]+[Line2D([],[],color=c,label=l) for c,l in [('#0b408c','实录中心线'),('#00a686','分段规划成功')]]+[Line2D([],[],marker='x',color='#d52329',ls='',label='失败段起点')],loc='lower center',ncol=8,frameon=False)
fig.tight_layout(rect=(0,.06,1,1));fig.savefig(root/'map.png',dpi=155,bbox_inches="tight",pad_inches=.25)
fig,axes=plt.subplots(3,2,figsize=(12,11))
for ax,field,title,cm,lo0,hi0 in zip(axes.flat,['ground_z','slope','roughness','pos_obs','neg_obs','inflation'],['近距地面高度 (m)','坡面倾角 (°)','粗糙度 (m)','正障碍源','负障碍源','硬膨胀覆盖'],['terrain','magma','viridis','Reds','Blues','Reds'],[-.6,0,0,0,0,0],[.65,20,.1,1,1,1]):
 v=L[field]
 if field=='ground_z':v=np.where(L['near'],v,np.nan)
 q=ax.imshow(v,origin='lower',extent=[x,x+w*r,y,y+h*r],interpolation='nearest',cmap=cm,vmin=lo0,vmax=hi0)
 ax.set(xlim=(-4,125),ylim=(-5,68),title=title)
 if hi0!=1:fig.colorbar(q,ax=ax,shrink=.75)
fig.tight_layout();fig.savefig(root/'six.png',dpi=140)
