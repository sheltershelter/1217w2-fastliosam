from data import *
from pathlib import Path
import sqlite3,struct
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
root=Path('terrain2')
T=1797472827.2046192
imu=[]
for file in sorted((Path.home()/'data/bags/field_20261217_100027').glob('*.db3')):
 c=sqlite3.connect(file.as_uri()+'?immutable=1&mode=ro',uri=True)
 for buf, in c.execute("select data from messages where timestamp between ? and ? and topic_id in (select id from topics where name='/imu/raw_data')",(int((T+526)*1e9),int((T+582)*1e9))):
  msg=deserialize_message(buf,Imu);q=msg.orientation
  imu.append([msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9-T,q.x,q.y,q.z,q.w])
imu=np.array(sorted(imu));ang=Rotation.from_quat(imu[:,1:]).as_euler('xyz',degrees=True)[:,1]
sel=(t[:,0]-T>530)&(t[:,0]-T<582)
tx,ty,tz=t[sel,1:4][::-1].T
def xat(y0):return np.interp(y0,ty,tx)
def timeat(y0):return np.interp(y0,ty,t[sel,0][::-1]-T)
yc=np.arange(10,50.1,.2)
mask=(Y>=9.8)&(Y<50.2)&(abs(X-xat(Y))<1.5)
dx=X[mask]-xat(Y[mask]);yy=Y[mask];zz=Z[mask]
def track(off):
 return np.array([np.nanmedian(zz[(abs(dx-off)<.27)&(abs(yy-u)<.13)]) for u in yc])
layers=np.array([track(u) for u in [-.65,0,.65]])
height=np.nanmedian(layers,axis=0)
old=np.load('weighted/verified.npz')['grid'];new=np.load(root/'verified.npz')['grid'];back=(old<99)&(new>=99)
jj,ii=np.where(back);xb=x+(ii+.5)*r;yb=y+(jj+.5)*r
for a0,b0 in [(49.2,45),(45,35),(35,10),(45,10),(48,30)]:
 sel0=(yc<=a0+.01)&(yc>=b0-.01)
 def angle(z):
  ok=sel0&np.isfinite(z)
  return np.degrees(np.arctan(-np.polyfit(yc[ok],z[ok],1)[0]))
 bsel=(yb>b0)&(yb<=a0)&(abs(xb-xat(yb))<1.5)
 route=(xy[:,1]>b0)&(xy[:,1]<=a0)&(abs(xy[:,0]-xat(xy[:,1]))<1.5)
 print(a0,b0,'t',timeat(a0),timeat(b0),'angle',[round(angle(z),2) for z in [height,*layers]],'dz',np.interp(b0,yc,height)-np.interp(a0,yc,height),'imu',np.percentile(ang[(imu[:,0]>=timeat(a0))&(imu[:,0]<=timeat(b0))],[5,50,95]),'back',bsel.sum(),'m',sum(route&back[j,i])*.02)
west=(xy[:,0]>34)&(xy[:,0]<38)&(xy[:,1]>30)&(xy[:,1]<48)
print('restored',sum(west&back[j,i])*.02,xy[west&back[j,i]][::5,:2])
print('profile',np.round(np.c_[yc[-31::2],layers[:, -31::2].T],2))
raw=np.load('raw/processed_map.npz')['grid']
q=(raw>=99)&~np.load(root/'final.npz')['weak']
p=np.load(root/'planes.npz')
v=np.load(root/'evidence.npz');tr=v['votes'][0];span=v['span'][0]
for key in np.unique((j*w+i)[west&back[j,i]]):
 row,col=divmod(key,w)
 print('restored',x+(col+.5)*r,y+(row+.5)*r,'raw',raw[row,col], 'v1',old[row,col])
 for dy in range(-2,3):
  for dx0 in range(-2,3):
   ix=(row+dy,col+dx0)
   if dy**2+dx0**2<=4 and q[ix]:
    print('source',dx0,dy,np.round([p[k][ix] for k in ['up','down','up2','down2']],3),tr[:,ix[0],ix[1]],np.round(span[:,ix[0],ix[1]],2))
for ix in [(int((Y0-y)/r),int((X0-x)/r)) for X0,Y0 in [(35.78,30.47),(35.78,30.67),(36.38,41.07)]]:
 print('cell',ix,'weak signed',np.load(root/'signed.npz')['weak'][ix],'hold',np.load('hold.npz')['hits'][ix],'counts',mid[ix],ground[ix])
 for file in ['evidence','check']:
  vv=np.load(root/(file+'.npz'))
  for d0 in range(2):print(file,d0,vv['votes'][d0,:,ix[0],ix[1]],np.round(vv['span'][d0,:,ix[0],ix[1]],1))
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from scipy.ndimage import median_filter
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False})
fig,axes=plt.subplots(3,1,figsize=(12,7.4),sharex=True,gridspec_kw={'height_ratios':[3,2,1]})
for ax in axes:
 for x1,x2,c0 in [(49.2,45,'#ffecd6'),(45,35,'#eeeeee'),(35,10,'#e1f4ec')]: ax.axvspan(x1,x2,color=c0)
 ax.grid(axis='y',color='white')
ax=axes[0]
for line in layers:ax.plot(yc,line,color='#8699af',lw=.9,alpha=.8)
ax.plot(yc,height,color='#004880',lw=2,label='三条点云纵剖面的中位高程')
ax.plot(ty,tz-.374,color='#ba4d1e',ls='--',label='IMU 轨迹扣除约 0.374 m 安装高度')
ax.set_ylabel('地图高程 (m)');ax.legend(loc='lower right',fontsize=9)
for loc,label in [(47.1,'下坡 8.5°'),(40,'过渡段 0.6°'),(22,'缓上坡 2.1°')]:ax.text(loc,.55,label,ha='center',weight='bold')
ax.set_ylim(-.82,.73);ax.set_title('西侧道路纵断面    |    按行车方向从左向右',loc='left',fontsize=15)
axes[1].plot(np.interp(imu[:,0],timeat(ty)[::-1],ty[::-1]),-median_filter(ang,31),lw=1,c='#185e58')
axes[1].axhline(0,color='gray',lw=.7);axes[1].set_ylabel('车头向上为正 (°)')
for level,b0 in [(1,old),(0,new)]:
 k0=(xy[:,1]>10)&(xy[:,1]<49.2)&(abs(xy[:,0]-xat(xy[:,1]))<1.5)&(b0[j,i]>=99)
 axes[2].scatter(xy[k0,1],np.full(k0.sum(),level),s=22,marker='s',c='#762439')
axes[2].scatter(xy[west&back[j,i],1],np.zeros(sum(west&back[j,i])),s=30,marker='s',c='#f47b00',label='西侧复核区重新变硬')
axes[2].set(ylim=(-.6,1.6),yticks=[0,1],yticklabels=['第二轮硬格','第一轮硬格'],xlabel='地图 Y (m)    |    橙色为原西侧统计区内重新变硬的路段',xlim=(50,10))
fig.tight_layout();fig.savefig(root/'slope.png',dpi=160)
