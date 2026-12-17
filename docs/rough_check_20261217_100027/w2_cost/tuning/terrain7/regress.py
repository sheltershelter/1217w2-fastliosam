from data import *
from pathlib import Path
from rules import votes
root=Path('terrain7')
ref=Path('terrain6')
a6=np.load(ref/'layers.npz');a7=np.load(root/'layers.npz')
for name in ['ground_z','near','slope','roughness']:
 assert np.array_equal(a6[name],a7[name],equal_nan=True),name
print("unchanged terrain fields")
for key in ['pos_obs','neg_obs','hard']:
 q0=a6[key];q1=a7[key]
 print(key,'lost/gained',np.sum(q0&~q1),np.sum(q1&~q0))
 assert not np.any(q0&~q1)
wall=np.loadtxt(ref/'walls.csv',delimiter=',',skiprows=1);ix,iy=((wall[:,:2]-[x,y])/r).astype(int).T
print('wall sources',len(ix),*[q['pos_obs'][iy,ix].sum() for q in [a6,a7]])
for field in ['audit_pos','audit_neg','raw_pos','raw_neg']:
 flag=a7[field]
 print('common',field,'n',flag.sum(),'miss old/new',*[np.sum(flag&~q['hard']) for q in [a6,a7]])
# Independent scan proxy: require repeated low tops, no tall returns in those frames, outside rear cone.
floor=a7['floor'].ravel()
count=np.zeros(a.size,'i4');first=np.full(a.size,np.inf);last=-first.copy()
for part in ref.glob('near*.npy'):
 ids,d,mn,med,mx,hi,n,vx,vy,ts=np.load(part,mmap_mode='r')
 ids=ids.astype(int)
 rear=(vx>=-3.5)&(vx<=-.4)&(abs(vy)<1.4)
 f=floor[ids]
 good=(ts%5==2)&~rear&(n>=2)&(hi-f>=.16)&(mx-f<=.22)
 np.add.at(count,ids[good],1)
 np.minimum.at(first,ids[good],ts[good]);np.maximum.at(last,ids[good],ts[good])
proxy=(count>=3)&(last-first>=15)
print('held 16-22 proxy',proxy.sum(),*[q['pos_obs'].ravel()[proxy].sum() for q in [a6,a7]])
new=(a7['hard']&~a6['hard']).ravel()
sel=np.flatnonzero(new|proxy)
np.savetxt(root/'inspect.csv',np.c_[x+(sel%w+.5)*r,y+(sel//w+.5)*r,count[sel],proxy[sel],new[sel],a6['pos_obs'].ravel()[sel],a7['pos_obs'].ravel()[sel]],delimiter=',',fmt='%.4f',comments='',header='x,y,held_frames,low_proxy,new_hard,old_pos,new_pos')
for case in ['base','one','trial']:
 old=np.load(ref/(case+'_verified.npz'))['grid'];g=np.load(root/(case+'_verified.npz'))['grid']
 assert np.array_equal(g,np.load(root/(case+'.npz'))['grid'])
 assert np.array_equal(old,np.load(root/'reference'/(case+'.npz'))['grid'])
 print(case,'hard losses',np.sum((old>=99)&(g<99)),'unknown->soft',np.sum((old<0)&(g>=0)&(g<99)))
 def routes(folder):
  return {tuple(s.split()[1:3]):s.split()[3:] for s in (folder/(case+'.log')).read_text().splitlines() if s.startswith('ROUTE ')}
 prev=routes(ref);now=routes(root)
 print('routes',len(now),'success',sum(v[0]=='OK' for v in now.values()),'lost',[k for k in prev if prev[k][0]=='OK' and now.get(k,['missing'])[0]!='OK'])
 assert len(now)==12
 for k,v in now.items():
  if v[0]=='OK':assert v[-1]=='0'
for panel in [a6,a7]:
 print('proxy: pos, hard, inflated',*[q.ravel()[proxy].sum() for q in (panel['pos_obs'],panel['hard'],panel['inflation'])])
for key in ['raw','audit']:
 flags=a7[key+'_pos']|a7[key+'_neg']
 print('fixed reference union',key,flags.sum(),*[np.sum(flags&~p['hard']) for p in (a6,a7)])
print('new hard overlap raw heldout',np.sum(new&(a7['raw_pos']|a7['raw_neg']).ravel()))
with open(root/'routes.csv','w') as f:
 print('case,start_m,end_m,v6,v7,length_m,max_step_m,min_distance_to_source_center_m,hard_or_unknown_samples',file=f)
 for case in ['base','one','trial']:
  prev=routes(ref);now=routes(root)
  for k,v in now.items():
   assert v[0]==prev[k][0],(case,k)
   print(','.join([case,*k,prev[k][0],*v])+(',,,,' if v[0]=='FAIL' else ''),file=f)
