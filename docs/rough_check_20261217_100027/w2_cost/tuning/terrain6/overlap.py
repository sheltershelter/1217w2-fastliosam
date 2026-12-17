from data import *
L=np.load('terrain6/layers.npz')
H=L['hard']; sl=L['slope'];rough=L['roughness']; known=L['near']&np.isfinite(sl)
sft=np.maximum(np.interp(sl,[0,12,16],[0,55,90]),np.interp(rough,[.02,.09],[0,85]))
init=np.nan_to_num(sft).round().astype('i2')
def soft(g):
 for _ in range(2):g=np.maximum(g,nd.maximum_filter(g,footprint=nd.generate_binary_structure(2,1))-24)
 g[~known]=-1
 return g
check=soft(init.copy());assert np.array_equal(check,L['soft'])
nohard=soft(np.where(H,0,init))
for k in ['base','one','trial']:
 g=np.load('terrain6/'+k+'_verified.npz')['grid']
 clear=.5 if k=='trial' else .65
 free=(g>=0)&(g<99)
 allowed=nd.distance_transform_edt(free)*r>=clear
 diff=free&(nohard<g)
 print(k,'softFromHard',diff.sum(),'allowed',np.sum(diff&allowed),'rawFree',np.mean(free[j,i]),'afterClear',allowed[j,i].mean())
print('base unknown before',sum((~known)[j,i]),'hard centerline',H[j,i].mean())
print('only hard no inflation, clearance .65',np.mean(nd.distance_transform_edt(known&~H)[j,i]*r>=.65))
for angle in [8.53,12,16]:print(angle,'effective threshold m',.16+.1*np.tan(np.radians(angle)))
