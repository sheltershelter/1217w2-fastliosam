exec(open('terrain5/model.py').read().split("print('target21")[0])
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False})
cases=['A','B','C','D','E','E_review']
maps=[np.load(root/(c+'_verified.npz'))['grid'] for c in cases]
rel=np.load(root/'E_review.npz')['release']
corridor=np.zeros_like(seed);corridor[j[steep],i[steep]]=True
print('before/after sources',*[sum((expand(corridor)&q).ravel()) for q in [seed,seed&~rel]])
print('descent direct/buffer',*[round(.02*g[j,i][steep].sum(),2) for g in [seed&~rel,expand(seed&~rel)&~(seed&~rel)]])
print('targets near z discrepancy',np.round(np.percentile(np.abs(B-plane)[targets],[50,90,100]),3))
print('reclassified 21 still hard',sum(targets&sub(rel)&(sub(maps[-1])>=99)))
for c,g in zip(cases,maps):
 assert np.array_equal(g,np.load(root/(c+'.npz'))['grid'])
 print(c,'21 hard',sum(targets&(sub(g)>=99)))
np.savetxt(root/'target21.csv',np.c_[x+(cells%w+.5)*r,y+(cells//w+.5)*r,down,obs['near'],obs['low'],obs['farLow'],obs['valLow'],B-plane,bs,cs,sub(block),sub(rel),sub(maps[-1])][targets],delimiter=',',header='x,y,depth,near,near_low,far_low,audit_low,near_minus_plane,near_spread,weighted_spread,veto,reclassified,final_cost',comments='',fmt='%.4f')
fig,(ax,az)=plt.subplots(2,1,figsize=(12,6.8),gridspec_kw={'height_ratios':[1,1.3]})
for level,g in enumerate(maps[::-1]):
 mask=g[j,i]>=99;ax.scatter(ss[mask],np.full(mask.sum(),level),marker='s',c='#8c3648',s=13)
ax.set(yticks=range(6),yticklabels=['E 复核','E','D','C','B','A'],xlim=(0,ss[-1]),xlabel='沿实录轨迹的累计距离 (m)',ylim=(-.6,5.6))
ax.axvspan(ss[steep].min(),ss[steep].max(),color='#efbb4b',alpha=.45)
ax.set_title('第一包   |   深红为中心线落入硬障碍的路段，黄色标记陡下坡',loc='left',fontsize=14)
k=(xy[:,1]>=42)&(xy[:,1]<50)&(abs(xy[:,0]-36)<1.5)
for ar,col,name in [(plane,'#235a91','第四轮分段地面'),(B,'#079379','B 近距高度'),(C,'#dc852e','C 加权高度')]:
 az.plot(xy[k,1],layer(ar,np.nan)[j,i][k],color=col,lw=1.8,label=name)
az.scatter(y+(cells[targets]//w+.5)*r,plane[targets]-down[targets],s=24,c='#922837',label='21 个异常源格的最低点')
az.set(xlim=(50,42),xlabel='西侧地图 Y (m)，按行车方向排列',ylabel='地图高程 (m)')
az.grid(alpha=.2);az.legend(ncol=2,frameon=False)
fig.tight_layout();fig.savefig(root/'compare.png',dpi=165)
