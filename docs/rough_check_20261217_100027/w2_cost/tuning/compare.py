from data import *
from pathlib import Path
p=np.load('scans.npz') if Path('scans.npz').exists() else None
hold=np.load('hold.npz')['hits'];test=(hold>=4)&(a>=99)
print('variant,hard_pct,max_run,west_pct,demoted,dense_lost,repeated_lost,repeated_total,flat_demoted,unknown_m,hold_lost,hold_total')
for name in ['../B']+sorted(str(q.parent) for q in Path('.').glob('*/processed_map.npz')):
 m1=np.load(name+'/processed_map.npz');b=m1['grid'];assert np.allclose(m1['xy'],m['xy']) and a.shape==b.shape
 hard=b[j,i]>=99
 west=(xy[:,0]>34)&(xy[:,0]<38)&(xy[:,1]>30)&(xy[:,1]<48)
 runs=np.diff(np.flatnonzero(np.diff(np.r_[False,hard,False])).reshape(-1,2),axis=1)
 lost=(a>=99)&(b<99)
 rep=(p['hits']>=4)&(a>=99) if p else np.zeros_like(lost)
 flat=(p['hits']==0)&(p['flat']>=5) if p else rep
 print(name,round(100*hard.mean(),2),round(runs.max()*.02,2),round(100*hard[west].mean(),2),lost.sum(),(lost&(mid>=8)&(ground>=3)).sum(),(lost&rep).sum(),rep.sum(),(lost&flat).sum(),round(.02*sum(b[j,i]<0),2),(lost&test).sum(),test.sum(),sep=',')
