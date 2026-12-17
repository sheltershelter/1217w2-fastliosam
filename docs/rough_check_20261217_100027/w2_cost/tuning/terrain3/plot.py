from data import *
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False})
def read(n):return np.load(n+'.npz')['grid']
old=read('terrain2/verified');v=read('terrain3/verified');nf=read('terrain3/no_follow')
assert np.array_equal(v,read('terrain3/final'))
print('follow-only',((nf>=99)&(v<99)).sum(),'unknown change',((old<0)!=(v<0)).sum())
k=(xy[:,1]>10)&(xy[:,1]<50)&(abs(xy[:,0]-35)<2.5)
I,J=i[k],j[k];Y=xy[k,1]
p=np.load('terrain3/planes.npz')
slope=np.degrees(np.arctan(np.linalg.norm(p['plane'][J,I,:2],axis=1)))
rough=np.maximum(p['rmse'][J,I],p['rough'][J,I]/2)*100
fig,ax=plt.subplots(3,1,figsize=(12,6.8),sharex=True,gridspec_kw={'height_ratios':[1,1,1.4]})
for u in ax:
 for l,h0,c in [(49.2,45,'#ffead5'),(45,35,'#e9edf3'),(35,10,'#e3f3ea')]:u.axvspan(l,h0,color=c)
 u.grid(axis='y',color='white')
ax[0].plot(Y,slope,color='#125984');ax[0].set_ylabel('坡面倾角 (°)')
ax[0].set_title('西侧道路   |   沿车体中心线采样，按行驶方向排列',loc='left',fontsize=15,pad=12)
for xpos,lab in [(47.1,'陡下坡'),(40,'过渡段'),(22,'缓上坡')]: ax[0].text(xpos,12.8,lab,ha='center')
ax[0].set_ylim(0,14)
ax[1].plot(Y,np.minimum(rough,9),color='#176557')
for val in [1.5,3,4.5]: ax[1].axhline(val,color='#888',ls=':',lw=.8)
ax[1].set_ylabel('粗糙度 (cm)');ax[1].set_ylim(0,9.5)
for row,g in enumerate([v,nf,old,a]):
 hard=g[J,I]>=99
 ax[2].scatter(Y[hard],np.full(hard.sum(),row),marker='s',s=54,c='#842541')
for mask,col in [((nf[J,I]>=99)&(v[J,I]<99),'#008379'),((old[J,I]>=99)&(nf[J,I]<99),'#dd9414')]:
 ax[2].scatter(Y[mask],np.zeros(mask.sum()),marker='s',s=54,c=col)
ax[2].set(yticks=range(4),yticklabels=['第三轮','不处理跟随回波','第二轮','原图 B'],ylim=(-.6,3.6),xlim=(49.5,10),xlabel='地图 Y (m)')
fig.legend(handles=[Patch(color=c,label=l) for c,l in zip(['#842541','#008379','#dd9414'],['硬障碍','跟随回波复核后降级','坡面与粗糙度复核后降级'])],loc='lower center',ncol=3,frameon=False)
fig.tight_layout(rect=(0,.06,1,1));fig.savefig('terrain3/compare.png',dpi=175)
