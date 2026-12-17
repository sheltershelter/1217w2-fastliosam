"""Count DP edges and post-DP paths separately. Geometry is checked in original coordinates."""
from pathlib import Path
import sys,csv,math,json
from collections import Counter,defaultdict
import numpy as np
from types import SimpleNamespace
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent/'w2_clearance_20261214'))
from measure import frames,fmt,clearance,cKDTree
from gaps import analyze
tmp=Path(sys.argv[1])
modes=['w2','shared','ramp']
keys='calls l1 l2 step fold curv dk degenerate early terminal start travel near05 near1 slope other pass candidates join center lateral profile accepted'.split()
passes=['regular4','slow4','slow2.5']
def save(name,rows):
    with (here/name).open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for row in rows for k in row)),lineterminator='\n')
        w.writeheader();w.writerows(rows)
walls=[]
for row in csv.reader((tmp/'wall_p1.csv').open()):
    m,pad,n,offset,normal,slow,turn=map(int,row)
    walls.append(dict(mode=modes[m],pad=pad,gap=round(n*.3,1),offset_cm=offset,normal=normal,slow=slow,turn=turn))
assert len(walls)==2562
save('walls.csv',walls)
for m in modes:
    print('walls',m,[min(x['gap'] for x in walls if x['mode']==m and x[k] and x['offset_cm']==0 and x['pad']) for k in ['normal','slow','turn']])
old=list(csv.reader((tmp/'old_meta.csv').open()))
meta=np.load(tmp/'paths.npz')['meta']
def scenes():
    for idx,stamp,sub,tr,a,r,n,c,g,xy,v,p,res in frames():
        def tree(mask):
            y,x=np.where(mask)
            return cKDTree((np.c_[x,y]+.5)*res-15)
        yield stamp,(tr,tree(r>=99),tree(r<0),res/2)
scene=dict(scenes())
zero=SimpleNamespace(translation=SimpleNamespace(x=0,y=0),rotation=SimpleNamespace(x=0,y=0,z=0,w=1))
def bar(index):
    length,code=divmod(int(float(index)),1000)
    half,col=divmod(code,100)
    y=np.arange(50-half,50+half)
    tree=cKDTree((np.c_[np.full(len(y),col),y]+.5)*.3-15)
    return zero,tree,cKDTree(np.empty((0,2))),.15
samples=[];counts=[];totals=defaultdict(Counter)
def parse(file,fresh):
    n=0
    with (tmp/file).open() as f:
        for line in f:
            a=line.split()
            i,m=int(a[0]),int(a[1])
            assert i==n//3 and m==n%3
            n+=1
            if fresh:
                goal,stamp,subset,deg=meta[i]
                group='field';family=int(goal);key=fmt(stamp);angle=int(deg)
            else:
                _,group,family,key=old[i];angle=''
            state=a[2]
            row=dict(dataset=group,id=i,source=family,stamp_or_bar=key,residual=angle,mode=modes[m],result=state)
            if state in ('normal','slow') and group in ('field','short'):
                path=np.array(a[3+len(passes)*len(keys):],float).reshape(-1,3)
                tr,hard,unk,cell=scene[stamp] if fresh else bar(key)
                # Synthetic bars can be farther from the initial 3 m.
                stats=analyze(path,tr,hard,unk,cell)
                if fresh:
                    d1,d2,at=clearance(path,tr,hard,cell)
                    stats.update(first3_m=round(d1,5),minimum_m=round(d2,5),station_m=round(at,4))
                row.update(stats)
            samples.append(row)
            for j,label in enumerate(passes):
                b=3+j*len(keys)
                z=dict(zip(keys,map(int,a[b:b+len(keys)])))
                if not z['calls']:continue
                assert z['calls']==1 and z['other']>=0
                assert z['l1']+z['l2']==sum(z[x] for x in 'fold curv dk degenerate terminal start travel slope other pass'.split()),(i,m,j,z)
                assert z['candidates']==sum(z[x] for x in 'join center lateral profile accepted'.split())
                totals[group,modes[m],label].update(z)
                counts.append(dict(dataset=group,id=i,mode=modes[m],stage=label,**z))
    assert n==3*(len(meta) if fresh else len(old))
parse('fresh.out',True)
parse('history.out',False)
save('observations.csv',samples)
save('rounds.csv',counts)
save('totals.csv',[dict(dataset=g,mode=m,stage=p,**d) for (g,m,p),d in sorted(totals.items())])
ok=('normal','slow')
pairs={}
for g in ['field','short','history','control']:
    def filt(m):return [r for r in samples if r['dataset']==g and r['mode']==m]
    ref=filt('w2')
    pairs[g]={}
    for m in modes:
        rows=filt(m)
        successful=[r for r in rows if r['result'] in ok]
        plus=[y for x,y in zip(ref,rows) if x['result'] not in ok and y['result'] in ok]
        minus=[y for x,y in zip(ref,rows) if x['result'] in ok and y['result'] not in ok]
        rec=dict(outcomes=Counter(r['result'] for r in rows),gained=len(plus),lost=len(minus),
                 transitions=Counter(x['result']+'>'+y['result'] for x,y in zip(ref,rows) if x['result']!=y['result']))
        if g in ['field','short']:
            rec.update(min_lower=min(r['lower_m'] for r in successful),with20=sum(r['pass_20cm'] for r in successful),
               unknown=sum(r['touch_unknown_3m'] for r in successful),new_unknown=sum(r['touch_unknown_3m'] for r in plus))
        if g=='field':
            rec.update(min_gap=min(r['minimum_m'] for r in successful),goals=[sum(r['source']==i for r in successful) for i in range(1,7)])
        if g=='short':rec.update(new_bars=[int(float(r['stamp_or_bar'])) for r in plus])
        if g=='history':rec.update(per_bag=Counter(r['source'] for r in successful))
        if g=='control':
            assert all(int(float(r['stamp_or_bar']))%40000<4000 for r in successful)
            assert not any(r['result']=='slow' and float(r['stamp_or_bar'])>=40000 for r in rows)
        pairs[g][m]=rec
        print(g,m,rec['outcomes'],len(plus),len(minus))
(here/'summary.json').write_text(json.dumps(pairs,indent=2)+'\n')
