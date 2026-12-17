from data import *
from pathlib import Path
import matplotlib as mpl
mpl.use('Agg')
from matplotlib import pyplot as plt
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False})
root=Path('terrain7')
a7=np.load(root/'layers.npz');a6=np.load('terrain6/layers.npz')
new=a7['hard']&~a6['hard']
row,col=np.where(new);ids=row*w+col
held=a7['raw_pos']|a7['raw_neg']
xx=x+(col+.5)*r;yy=y+(row+.5)*r
fig,ax=plt.subplots(figsize=(11,6.3))
ax.imshow(np.where(a6['hard'],2,np.where(a6['near'],1,0)),origin='lower',extent=[x,x+w*r,y,y+h*r],cmap=mpl.colors.ListedColormap(['#e4e9eb','#fdfdf9','#919aa6']),interpolation='nearest')
ax.plot(*path[:,:2].T,color='#38659c',lw=1.3,label='实录车体中心线')
q=held[new]
for flag,color,label in [(q,'#007462','留出帧有重复高差证据 (5)'),(~q,'#c35d22','留出帧未确认 (9)')]:
 ax.scatter(xx[flag],yy[flag],c=color,s=60,edgecolor='white',lw=.7,label=label)
ax.set(xlim=(-6,127),ylim=(-5,76),xlabel='地图 X (m)',ylabel='地图 Y (m)')
ax.legend(loc='upper left',framealpha=.95)
ax.set_title('第七轮  |  新增 14 个硬障碍源格，邻近点在图上可能重合',loc='left',fontsize=14)
fig.tight_layout();fig.savefig(root/'changes.png',dpi=145)
np.savetxt(root/'new_hard.csv',np.c_[xx,yy,a7['raw_pos'][new],a7['raw_neg'][new],a7['slope'][new]],fmt='%.4f',delimiter=',',comments='',header='map_x,map_y,heldout_positive,heldout_negative,slope_deg')
