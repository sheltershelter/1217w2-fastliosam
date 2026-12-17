from data import *
from pathlib import Path
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
mpl.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,'font.size':11})
root=Path('terrain10')
fig,(ax,b)=plt.subplots(2,1,figsize=(10,7),layout='constrained')
c=np.loadtxt(root/'cells.csv',delimiter=',',skiprows=1)
mask=(abs(c[:,3])<1.21)&(c[:,2]>-1.5)&(c[:,2]<4.2)
for tag,color,title in [(c[:,6]>=3,'#98d3c2','至少 3 帧'),((c[:,6]<3)&(c[:,6]>0),'#ffbd56','仅 1～2 帧'),(c[:,6]==0,'#bc4850','无后续地面帧')]:
 sel=mask&tag
 ax.scatter(c[sel,2],c[sel,3],marker='s',s=164,c=color,label=title)
ax.plot(xy[:205,0],xy[:205,1],color='#243b57',lw=2)
ax.scatter(*xy[0,:2],marker='*',s=230,color='#153055',label='原起点')
ax.set(aspect='equal',xlabel='地图 X (m)',ylabel='地图 Y (m)',title='起点区域  |  最后一次高回波之后的地面观测（训练帧）')
ax.legend(loc='center left',bbox_to_anchor=(1,0.5),frameon=False)
p=np.loadtxt(root/'extended.csv',delimiter=',',skiprows=1)
for k,color,title in [(10,'#a0afb9','即时上限'),(11,'#116a81','当前反应时间 0.42 s'),(12,'#d2781e','试验反应时间 0.60 s')]:
 b.plot(p[:,0],p[:,k],lw=2,ls='--' if k==12 else '-',color=color,label=title)
b.axvspan(516.43,517.34,color='#bd4649',alpha=.13,label='俯仰突变区间')
b.set(xlim=(510,521),ylim=(.30,.70),xlabel='第一包相对时间 (s)',ylabel='速度上限 (m/s)',title='沿实际采集轨迹计算的速度上限  |  非控制指令或实测车速')
b.legend(ncol=2,loc='upper right',fontsize=9,frameon=False)
b.grid(alpha=.16)
fig.savefig(root/'diagnosis.png',dpi=155)
