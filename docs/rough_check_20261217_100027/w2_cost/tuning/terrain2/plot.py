from data import *
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False})
b=np.load('terrain2/verified.npz')['grid']
assert ((a>=99)&(b<99)).sum()==8502 and np.array_equal(a<0,b<0)
fig,(ax,az)=plt.subplots(1,2,figsize=(14,6),gridspec_kw={'width_ratios':[3,1]})
colors=['#d7dfe6','#fffdf8','#cde5db','#f7d99b','#84324a','#06aaa7']
z=np.select([a<0,(a>=99)&(b<99),b>=99,b>60,b>0],[0,5,4,3,2],1)
for u,box,title in [(ax,(-6,127,-6,70),'第一包  ·  W2 全局代价图     局部地面拟合与多帧复核'),(az,(28,44,28,52),'西侧道路局部')]:
 u.imshow(z,origin='lower',extent=[x,x+w*r,y,y+h*r],interpolation='nearest',cmap=mpl.colors.ListedColormap(colors),vmin=0,vmax=5)
 u.plot(*path[:,:2].T,lw=1,color='#1b4aba')
 u.axis(box);u.set_title(title,loc='left',pad=10);u.set_xlabel('map X (m)');u.set_ylabel('map Y (m)')
fig.legend(handles=[Patch(color=c,label=l) for c,l in zip(colors+['#1b4aba'],['未知','零代价','1–60','61–98','保留硬障碍','本次降为软代价','实录轨迹'])],loc='lower center',ncol=7,frameon=False)
fig.tight_layout(rect=(0,.07,1,1));fig.savefig('terrain2/comparison.png',dpi=170,bbox_inches='tight')
