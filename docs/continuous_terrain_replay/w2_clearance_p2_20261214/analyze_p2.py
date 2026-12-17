"""Matched outcome, actual raw grid and nominal rectangle checks for the isolated P2 runs."""
import csv,sys,math,json,hashlib
from types import SimpleNamespace
from collections import Counter,defaultdict
from pathlib import Path
from prepare_inputs import here,root,frames,fmt
from measure import cKDTree,np,interpolate,distances
from gaps import point_gaps
tmp=Path(sys.argv[1])
modes=['P1','P2_00','P2_10','P2_15','P2_20','P2_15E']
keys='calls l1 l2 step fold curv dk degenerate early terminal start travel near05 near1 slope other pass candidates join center lateral profile accepted'.split()
valid={'normal','slow'}
def save(name,data):
    with (here/name).open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for row in data for k in row)),lineterminator='\n')
        w.writeheader();w.writerows(data)
def read(file):
    with file.open() as f:return list(csv.DictReader(f))
def trees(grid,res):
    def tree(mask):
        y,x=np.where(mask)
        return cKDTree((np.c_[x,y]+.5)*res-15)
    return tree(grid>=99),tree(grid<0),res/2
def evaluate(path,pose,hard,un,cell):
    # The shared interpolator repeats the last pose at 3 m on shorter paths.
    length,xy,h=interpolate(path,pose)
    d=point_gaps(xy,h,hard,cell)
    step=np.linalg.norm(np.diff(xy,axis=0),axis=1)+math.hypot(.348,.290)*np.abs(np.diff(h))
    assert np.all(np.abs(np.diff(d))<=step+1e-7)
    lower=max(0.,np.min((d[:-1]+d[1:]-step)/2))
    unknown=point_gaps(xy,h,un,cell)
    u=np.flatnonzero((unknown<1e-9)&(length<=3.))
    return dict(min_m=round(min(d),6),lower_m=round(lower,6),hit=int(min(d)==0),
                unknown3=int(len(u)>0),unknown_s=round(length[u[0]],4) if len(u) else '',
                pass10=int(lower>=.1),pass15=int(lower>=.15),pass20=int(lower>=.2))
def field_meta():
    items=[]
    for idx,stamp,sub,tr,a,b,n,c,g,xy,v,p,res in frames():
        source=(tr,*trees(b,res))
        for rem in [15,10,5,0,-5]:
            items.append(('field',idx,fmt(stamp),rem,'paired',source))
    return items
def historical_meta():
    items=[]
    with np.load(tmp/'actual.npz') as grids,(tmp/'old_inputs.txt').open() as f:
        for row,line in zip(csv.reader((tmp/'paired.csv').open()),f,strict=True):
            i,group,family,key,layer=row
            a=line.split(' ',11)
            assert int(a[0])==int(i)
            meta=None
            if layer in ('paired','synthetic'):
                x,y,h=map(float,a[1:4])
                tr=SimpleNamespace(translation=SimpleNamespace(x=x,y=y),rotation=SimpleNamespace(x=0,y=0,z=math.sin(h/2),w=math.cos(h/2)))
                meta=(tr,*trees(grids[i],float(np.float32(a[8]))))
            if group=='history':group='history' if layer=='paired' else 'fallback'
            items.append((group,family,key,'',layer,meta))
    return items
def walls():
    w=[]
    for line in (tmp/'p2_walls.csv').read_text().splitlines():
        m,p,n,shift,regular,slow,turn,stop0,stop20=map(int,line.split(','))
        w.append(dict(mode=modes[m],gap_m=round(n*.3,1),offset_cm=shift,regular=regular,slow=slow,turn=turn,stop0=stop0,stop20=stop20))
    assert len(w)==2562
    check=[a for a in read(root/'w2_tracking_margin_p1_20261214/walls.csv') if a['mode']=='shared' and a['pad']=='1']
    for row in w:
        ref=check[(round(row['gap_m']/.30)-2)*61+30+row['offset_cm']]
        assert int(ref['turn'])==row['turn']
        if row['mode']=='P1':assert int(ref['normal'])==row['regular'] and int(ref['slow'])==row['slow']
    save('walls.csv',w)
def analyze(tag,items):
    p1=read(root/'w2_tracking_margin_p1_20261214/observations.csv')
    ref=[r for r in p1 if r['mode']=='shared' and ((tag=='field')==(r['dataset']=='field'))]
    assert len(items)==len(ref)
    totals=defaultdict(Counter);rows=[]
    with (tmp/('p2_'+tag+'.out')).open() as f:
        for i,(group,family,key,angle,layer,meta) in enumerate(items):
            cache={}
            base=None
            for m,mode in enumerate(modes):
                a=next(f).split()
                assert (int(a[0]),int(a[1]))==(i,m)
                status=a[2]
                assert int(a[73])==int(meta is not None)
                good=status in valid
                if not m:
                    assert ref[i]['result']==status,(i,ref[i],a[:3])
                    base=(status,a[3:72],a[74:])
                if meta is None:assert base==(status,a[3:72],a[74:])
                r=dict(dataset=group,id=i,source=family,key=key,residual=angle,layer=layer,mode=mode,result=status,
                       ms=round(float(a[72]),4),base=base[0],same_path=int(good and base[0] in valid and a[75:]==base[2][1:]))
                for j,stage in enumerate(['regular','slow4','slow2.5']):
                    p=3+len(keys)*j
                    z=dict(zip(keys,map(int,a[p:p+len(keys)])))
                    assert z['l1']+z['l2']==sum(z[k] for k in 'fold curv dk degenerate terminal start travel slope other pass'.split())
                    assert z['candidates']==sum(z[k] for k in 'join center lateral profile accepted'.split())
                    totals[group,mode,stage].update(z)
                if good:
                    r['target_mps']=float(a[74])
                    if meta is not None:
                        code=tuple(a[75:])
                        if code not in cache:
                            path=np.asarray(code,float).reshape(-1,3)
                            cache[code]=evaluate(path,*meta)
                        r.update(cache[code])
                        if m==0 and group=='field':
                            assert r['unknown3']==int(ref[i]['touch_unknown_3m']) and abs(r['lower_m']-float(ref[i]['lower_m']))<.00002
                rows.append(r)
        assert not f.readline()
    save(tag+'.csv',rows)
    save(tag+'_stages.csv',[dict(dataset=g,mode=m,stage=s,**z) for (g,m,s),z in sorted(totals.items())])
def summarize():
    rows=read(here/'field.csv')+read(here/'other.csv')
    results=[]
    for group in ('field','history','fallback','short','control'):
        for mode in modes:
            v=[r for r in rows if r['dataset']==group and r['mode']==mode and r['result'] not in ('short','alignment','blocked')]
            ok=[r for r in v if r['result'] in valid]
            plus=[r for r in ok if r['base'] not in valid]
            lost=[r for r in v if r['base'] in valid and r['result'] not in valid]
            stat=dict(dataset=group,mode=mode,n=len(v),success=len(ok),slow=sum(r['result']=='slow' for r in ok),gain=len(plus),lost=len(lost),reselected=sum(r['same_path']=='0' for r in ok)-len(plus),
                      p95_ms=round(np.percentile([float(r['ms']) for r in v],95),3),over100=sum(float(r['ms'])>=100 for r in v))
            if group!='fallback':
                stat.update(minimum_m=min(float(r['min_m']) for r in ok),min_lower_m=min(float(r['lower_m']) for r in ok),
                    overlaps=sum(int(r['hit']) for r in ok),unknown3=sum(int(r['unknown3']) for r in ok),
                    new_unknown=sum(int(r['unknown3']) for r in plus),pass20=sum(int(r['pass20']) for r in ok),
                    confirmed20=sum(r['pass20']=='1' and r['unknown3']=='0' for r in ok))
            if group=='field':
                stat.update({'goal_'+str(k):sum(int(r['source'])==k for r in ok) for k in range(1,7)})
            if group=='control':
                assert all(float(r['key'])%40000<4000 and (float(r['key'])<40000 or r['result']!='slow') for r in ok)
            results.append(stat)
    save('summary.csv',results)
if __name__=='__main__':
    targets=sys.argv[2:] or ['field','other','summary']
    if 'field' in targets:
        walls()
        analyze('field',field_meta())
    if 'other' in targets:analyze('other',historical_meta())
    if 'summary' in targets:summarize()
