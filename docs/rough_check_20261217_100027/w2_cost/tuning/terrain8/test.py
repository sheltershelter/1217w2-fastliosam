from pathlib import Path
exec(Path('terrain7/build.py').read_text().split('np.savez_compressed')[0])
assert np.array_equal(hard,np.load('terrain7/layers.npz')['hard'])
def points(file,low=False):
 z=np.loadtxt(file,delimiter=',',skiprows=1)
 if low:z=z[z[:,3]==1]
 return tuple(np.floor((z[:,:2]-[x,y])/r).astype(int).T[::-1])
proxy=points('terrain7/inspect.csv',True)
wall=points('terrain6/walls.csv')
print('samples',len(proxy[0]),len(wall[0]))
elig=use&(n>=2)
np.savez_compressed('terrain8/context.npz',audit=layer((testpos|testneg)&valid),neg=layer(testneg&valid),pos=layer(testpos&valid),rear=layer(cnt(train&rear)),other=layer(cnt(train&~rear)))
print('case added removed direct hard inflated wall auditMiss rawMiss pitMiss pathHard% softMean')
for name,th,ratio,num,pit,roughmax,decay,mid in [
 ('both',.15,.25,3,.16,.09,24,55),
 ('joint',.15,.25,3,.16,.09,32,55),
 ('ref',.16,.25,3,.18,.09,24,55),('low15',.15,.25,3,.18,.09,24,55),('vote20',.16,.20,3,.18,.09,24,55),('vote30',.16,.30,3,.18,.09,24,55),('four',.16,.25,4,.18,.09,24,55),('pit16',.16,.25,3,.16,.09,24,55),('rough7',.16,.25,3,.18,.07,24,55),('rough11',.16,.25,3,.18,.11,24,55),('spread',.16,.25,3,.18,.09,16,55),('tight',.16,.25,3,.18,.09,32,55),('grade',.16,.25,3,.18,.09,24,70)]:
 pp=cnt(elig&(hi>=floor[k]+th)&((hi<=floor[k]+.8)|(mn>floor[k]+th)))>=np.maximum(num,ratio*cnt(elig))
 low=mn<top[k]-pit
 nn=cnt(train&low)>=np.maximum(3,.25*cnt(train&(~exclude|low)))
 pg=layer(pp&near)|far|vertical
 ng=layer(nn&near)
 hh=pg|ng|layer(slope>16)
 cc=layer(np.nan_to_num(np.maximum(np.interp(slope,[0,12,16],[0,mid,90]),np.interp(rough,[.02,roughmax],[0,85]))).round().astype('i2'))
 cc[hh]=0
 for _ in range(2):cc=np.maximum(cc,nd.maximum_filter(cc,footprint=nd.generate_binary_structure(2,1))-decay)
 cc[~known]=-1
 g=cc.astype('i1');g[nd.binary_dilation(hh)]=100
 if name=='ref':assert np.array_equal(g,np.load('terrain7/trial.npz')['grid'])
 vals=g[j,i]
 print(name,(hh&~hard).sum(),(hard&~hh).sum(),pg[proxy].sum(),hh[proxy].sum(),(g[proxy]==100).sum(),pg[wall].sum(),sum((testpos|testneg)&valid&~sub(hh)),sum((rawpos|rawneg)&valid&~sub(hh)),sum(testneg&valid&~sub(ng)),round(100*np.mean(vals==100),3),round(vals[(vals>=0)&(vals<99)].mean(),2))
 np.savez_compressed('terrain8/'+name+'.npz',grid=g,hard=hh,xy=m['xy'],res=r,frame=m['frame'])
