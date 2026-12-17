"""Contact audit, regression checks and counterexamples for the isolated experiment."""
from review import *
from extract import clouds, eligible
import json
import review

tmp=Path(sys.argv[1])
def read(p):
    with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))

def controls():
    target=np.array([[-1.,0,0]])+ORIGIN
    far=ORIGIN+np.array([[-2.,0,0],[-2.,.012,0],[-2.,-.012,0]])
    assert through(far,target)[0]
    for missing in [far[:0],far[:2],np.repeat(far[:1],5,axis=0),ORIGIN+(far-ORIGIN)*.55,
                    far+[0,.20,0],far+[0,0,.15]]:
        assert not through(missing,target)[0]
    assert recent([1,0,0,1,1]) and not recent([1,1,1,1,0]) and not recent([0,0,0,1,1])
    assert check_history(.03,1,.40)!='review'
    assert check_history(.07,3,.40)!='review'
    assert check_history(.07,1,.22)!='review'
    now=20*10**9
    sample=[26,2,0,10,10,10,10,0,0]
    assert eligible(now,sample)
    for index,value in [(2,1),(3,now),(4,0),(5,7),(6,0),(7,1)]:
        v=sample.copy()
        v[index]=value
        assert not eligible(now,v)
    assert not eligible(14*10**9,sample)
    stamps=[k*100000000 for k in range(6)]
    poses={s:(np.eye(3),np.zeros(3),True) for s in stamps}
    for conflict in ['empty','return','tf','lost']:
        review.past={}
        pp=poses.copy()
        rays={s:far for s in stamps}
        assert not earlier_witness(stamps,0,2,pp,rays,target[0])
        assert earlier_witness(stamps,0,3,pp,rays,target[0])
        if conflict=='return':rays[stamps[4]]=np.array([[-1.,0,-.04]])
        if conflict=='tf':pp[stamps[4]]=(np.eye(3),np.zeros(3),False)
        if conflict=='lost':stamps[-1]+=300000000
        if conflict=='empty':rays[stamps[4]]=far[:0]
        if conflict=='lost':
            pp[stamps[-1]]=poses[stamps[0]]
            rays[stamps[-1]]=far
        assert earlier_witness(stamps,0,5,pp,rays,target[0])==(conflict=='empty')

controls()
pose,cand,obs,hard,rays,total=pickle.load((tmp/'main.pkl').open('rb'))
stamps=list(pose)
times={clock(t):i for i,t in enumerate(stamps)}
v=ROOT.parent/'w2_clearance_p2_20261214/unknown_audit'
paths=read(v/'paths160.csv')
cells=read(ROOT.parent/'w2_startup_memory_20261214/contacts.csv')
points=[]
for t,m,n in clouds('main'):
    if t==stamps[0]:continue
    if t>stamps[37]:break
    R,o,_=pose[t]
    p=np.frombuffer(m.data,'<f4').reshape(-1,m.point_step//4)[:n,:3].astype(float)
    q=p[:,:2]@R[:2,:2].T+o[:2]-.1225*R[:2,2]
    k=(np.floor(q/.3)==[26,3]).all(1)
    if k.any():points.append(np.c_[p[k]@R.T+o,q[k],p[k,2]+.1225,np.full(k.sum(),stamps.index(t))])
a=np.vstack([z for z in obs[(26,2)] if z[0,-1]<=37]+points)
source=np.load(tmp/'map_ab.npz')['maps'][:,0]
ab=np.load(tmp/'main_ab.npz')
base=ab['base']
grids=ab['grids']
assert np.array_equal(base,source[:,0])
assert np.all((grids[0]!=base)<=(grids[1]!=base)) and np.all((grids[1]!=base)<=(grids[2]!=base))
labels=['strict','fresh','remembered','stable']
assert np.all((grids[3]!=base)<=(grids[2]!=base))
pcount=Counter(p['stamp'] for p in paths)
extra=[]
for r in cells:
    i=times[r['stamp']]
    y,x=int(r['row']),int(r['col'])
    assert int(r['gated_raw'])==source[i,1,y,x] and int(r['gated_inflated'])==base[i,y,x]
    if (x,y)!=(47,52): continue
    assert r['last_measured_hard_time']==clock(stamps[37])
    R,o,_=pose[stamps[i]]
    d=support_distance(a,R,o,[-.75,.75])
    assert int(r['path_count'])==pcount[r['stamp']]
    assert len(grids)==4 and np.all(grids[:,i,y,x]==-1)
    extra.append(dict(time=r['stamp'],paths=pcount[r['stamp']],gap_m=round(d.min(),5),
                      inside=int((d==0).sum()),within_10cm=int((d<=.10).sum())))
assert len(extra)==45 and sum(r['paths'] for r in extra)==160
write('next_cell.csv',extra)
summary=dict(next_cell={k:sum(r['paths'] for r in extra if test(r)) for k,test in {
    'direct':lambda r:r['inside']>0,'within3cm':lambda r:r['gap_m']<=.03,
    'multiple10cm':lambda r:r['within_10cm']>2}.items()})
planning=read(ROOT/'planning.csv')
follow=read(ROOT/'followup.csv')
assert len(planning)==405 and len(paths)==160
for k,label in enumerate(labels):
    changed=grids[k]!=base
    b=changed[:,51,47]
    ids={r['stamp'] for r in paths if b[times[r['stamp']]]}
    by_goal=Counter(p['goal'] for p in paths if p['stamp'] in ids)
    groups=np.split(np.flatnonzero(b),np.flatnonzero(np.diff(np.flatnonzero(b))!=1)+1)
    assert np.array_equal(grids[k][base>=0],base[base>=0])
    assert all(p['base']==p[label] and int(p[label+'_changed'])==0 for p in planning)
    summary[label]=dict(restored=int(changed.sum()),frames=int(changed.any(axis=(1,2)).sum()),
        b_frames=int(b.sum()),b_runs=len(groups),b_singletons=sum(len(g)==1 for g in groups),b_longest=len(max(groups,key=len)),
        b_contact_times=len(ids),b_paths=sum(by_goal.values()),by_goal=by_goal,
        old_first_unknown_remaining=sum('B' in r['first_cells'] and r['stamp'] not in ids for r in paths),
        planner=Counter(r[label] for r in planning),
        score_delta=sum(float(r[label+'_score_diff'] or 0)!=0 for r in planning),
        speed_delta=sum(float(r[label+'_speed_diff'] or 0)!=0 for r in planning))
    for p in paths:p[label+'_B']=int(p['stamp'] in ids)
write('paths160.csv',paths)
summary['followup']=dict(samples=len(follow),complete_5s=sum(float(r['available_s'])>=5 for r in follow),
   within_10cm=sum(bool(r['first_within_10cm_s']) for r in follow),
   within_2s=sum(float(r['first_within_10cm_s'] or 99)<=2 for r in follow),
   min_m=min(float(r['closest_5s_m']) for r in follow))
for name in ['main','old']:
    rows=read(ROOT/(name+'.csv'))
    summary[name]=dict(candidates=len(rows),status=Counter(r['status'] for r in rows))
    if name=='old':
        data=np.load(tmp/'old_ab.npz')
        assert len(data['base'])==1441 and not np.any(data['grids']!=data['base'])
(ROOT/'results.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=1))
