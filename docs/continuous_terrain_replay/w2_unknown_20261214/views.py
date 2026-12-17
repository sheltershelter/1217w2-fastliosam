from pathlib import Path
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap,Normalize
import numpy as np
d=Path(__file__).parent
x,y,z,_=np.loadtxt('src/map/2026-12-14_140126_W2_online/2026-12-14_14-01-26.pcd',skiprows=11).T
bg='#081320';fg='#eaf3ff';muted='#9eb4cc'
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'text.color':fg,'axes.labelcolor':muted,'axes.edgecolor':'#32455c','xtick.color':muted,'ytick.color':muted,'axes.facecolor':bg,'figure.facecolor':bg,'font.size':10})
cmap=LinearSegmentedColormap.from_list('height',[(0,'#427beb'),(.09,'#3ad6f2'),(.29,'#4ae4aa'),(.56,'#e2eb77'),(.78,'#ffae57'),(1,'#fb646c')])
def header(f,title,sub):
 f.text(.055,.931,title,fontsize=19,weight='bold')
 f.text(.055,.89,sub,color=muted,fontsize=10)
def bar(f,ax,norm,ticks):
 p=ax.get_position()
 c=f.colorbar(mpl.cm.ScalarMappable(norm=norm,cmap=cmap),cax=f.add_axes([p.x0,.063,p.width,.014]),orientation='horizontal',ticks=ticks)
 c.outline.set_visible(False);c.ax.tick_params(length=0,pad=4,labelsize=9)
f=plt.figure(figsize=(14,9))
header(f,'W2   /   三维点云俯视图','2026-12-14   14:01:26     ·     213,903 点     ·     坐标单位为米，颜色表示地图坐标系中的 Z 高度，各图色标独立')
for k in range(2):
 a=f.add_axes([.055+.488*k,.16,.417,.65]);a.set_aspect('equal');a.set(xlim=(-46,38),ylim=(-64,26),xlabel='X  (m)',ylabel='Y  (m)')
 a.set_axisbelow(True);a.grid(color='#203045',lw=.45)
 a.set_title(['全量点云','低层点云   /   Z ≤ 1.0 m'][k],loc='left',pad=12,fontsize=13,weight='bold')
 i=np.argsort(z);i=i[z[i]<=1] if k else i
 norm=Normalize(0,1 if k else 8.4)
 a.scatter(x[i],y[i],c=z[i],s=.98 if k else .72,linewidths=0,cmap=cmap,norm=norm,alpha=.94)
 a.scatter([0],[0],marker='+',c='white',s=120,lw=1.5)
 a.annotate('地图原点',(0,0),xytext=(10,14),textcoords='offset points',fontsize=9,bbox=dict(fc=bg,alpha=.88,ec='none'),arrowprops=dict(arrowstyle='-',color='white',lw=.8))
 bar(f,a,norm,np.arange(0,1.01,.2) if k else [0,1,2,3,4,5,6,7,8.4])
f.savefig(d/'pcd_top.png',dpi=190);plt.close(f)
f=plt.figure(figsize=(14,8))
header(f,'W2   /   三维点云斜视图','2026-12-14   14:01:26     ·     213,903 点     ·     正交投影，垂直方向未夸张     ·     颜色表示地图 Z 高度（m）')
a=f.add_axes([.055,.122,.89,.73]);a.set_aspect('equal');a.axis('off')
az,el=np.deg2rad([30,29]);u=x*np.cos(az)-y*np.sin(az);v=x*np.sin(az)+y*np.cos(az)
i=np.argsort(-v*np.cos(el)+z*np.sin(el));norm=Normalize(0,8.4)
a.scatter(u[i],(v*np.sin(el)+z*np.cos(el))[i],c=z[i],s=1.32,linewidths=0,cmap=cmap,norm=norm);a.margins(.018)
bar(f,a,norm,[0,1,2,3,4,5,6,7,8.4]);f.savefig(d/'pcd_3d.png',dpi=190)
