from data import *
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False})
from pathlib import Path
root=Path('terrain4')
old=np.load('terrain3/verified.npz')['grid'];v=np.load(root/'verified.npz')['grid'];m4=np.load(root/'piece.npz');assert np.array_equal(m4['grid'],v)
c=np.genfromtxt(root/'descent.csv',delimiter=',',skip_header=1)
ids=((c[:,1]-y)/r).astype(int)*w+((c[:,0]-x)/r).astype(int)
o=np.load(root/'returns.npz');d=o['dist'];hgt=o['dz'];mask=np.isin(o['ids'],ids[c[:,2]>=.25])
fig,axes=plt.subplots(2,1,figsize=(11,7),gridspec_kw={'height_ratios':[1.3,1]})
ax=axes[0]
k=(Y>43)&(Y<51)&(abs(X-35.9)<.47)
ax.scatter(Y[k],Z[k],s=2,c='#7995ad',alpha=.35,label='B 图点云')
for folder,color,label in [('terrain3','#d17027','单平面'),('terrain4','#00574d','分段拟合与单平面组合')]:
 p=np.load(folder+'/planes.npz')['plane'];rows=np.arange(h);ys=y+(rows+.5)*r;ix=int((35.9-x)/r)
 col=p[:,ix,2];ax.plot(ys,col,color=color,lw=2,label=label)
ax.scatter(c[:,1],Z.min()*0+p[:,:,2].ravel()[ids]-c[:,2],s=12,c='#a51b42',label='影响中心线的障碍源最低点')
ax.set(xlim=(51,43),ylim=(-1.05,.35),ylabel='地图 Z (m)',xlabel='沿行车方向的地图 Y (m)')
ax.legend(ncol=4,loc='upper right',fontsize=9)
ax.set_title('陡下坡与坡底   |   地面拟合和低点分布',loc='left',fontsize=15)
ax=axes[1]
sel=mask&(hgt<.3)&(hgt>-.85)
ax.scatter(d[sel],hgt[sel],s=2,color='#396e9d',alpha=.22)
flag=mask&(hgt<-.15)
ax.scatter(d[flag],hgt[flag],s=7,color='#a51b42',alpha=.7)
ax.axhline(-.15,ls='--',color='#a51b42');ax.axvline(9,ls='--',color='black')
for lo1,hi1 in [(1.1,9),(9,15),(15,25),(25,35)]:
 q=mask&(d>=lo1)&(d<hi1)
 print(lo1,hi1,q.sum(),(q&flag).sum(),(q&flag).sum()/q.sum()*100)
ax.set(xlim=(1,35),ylim=(-.82,.32),xlabel='原始回波水平距离 (m)',ylabel='相对局部地面高度 (m)')
ax.set_title('21 个低点栅格   |   红点为低于地面 15 cm 的回波，竖线为 9 m',loc='left',fontsize=12)
fig.tight_layout();fig.savefig(root/'profile.png',dpi=160)
fig,axes=plt.subplots(1,2,figsize=(13,6),gridspec_kw={'width_ratios':[2.6,1]})
z=np.select([v<0,(old>=99)&(v<99),v>=99,v>old,v>=61],[0,4,3,5,2],1)
colors=['#d8dfe5','#fbfcf6','#ffd279','#81324a','#00896f','#6b55c2']
for ax,box,title in zip(axes,[(-6,127,-6,70),(32,40,42,52)],['第四轮全局代价图','陡下坡局部']):
 ax.imshow(z,origin='lower',extent=[x,x+w*r,y,y+h*r],interpolation='nearest',cmap=mpl.colors.ListedColormap(colors),vmin=0,vmax=5)
 ax.plot(*path[:,:2].T,lw=1.4,color='#0081e0');ax.axis(box);ax.set_title(title,loc='left');ax.set_xlabel('map X (m)');ax.set_ylabel('map Y (m)')
fig.legend(handles=[Patch(color=c,label=l) for c,l in zip(colors+['#0081e0'],['未知','0–60','61–98','硬障碍','新增降级','软代价提高','轨迹'])],loc='lower center',ncol=7,frameon=False)
fig.tight_layout(rect=(0,.06,1,1));fig.savefig(root/'map.png',dpi=180)
