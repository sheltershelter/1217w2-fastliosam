from pathlib import Path
import csv,sys,json
from collections import Counter
tmp=Path(sys.argv[1]);here=Path(__file__).resolve().parent
checks=[]
def check(x,desc):
    if not x:raise RuntimeError(desc)
    checks.append('PASS '+desc)
def read(name):
    with name.open() as f:return list(csv.DictReader(f))
rows=read(here/'observations.csv')
baseline=[r for r in rows if r['mode']=='w2']
old=baseline[405:]
field=baseline[:405]
ref=[r for r in read(here.parent/'w2_clearance_20261214/scenarios.csv') if r['variant']=='w2']
check(len(ref)==405 and all((x['time'],x['angle'],x['result'],x['full_m'],x['touch_unknown_3m'])==
    (y['stamp_or_bar'],y['residual'],y['result'],y['minimum_m'],y['touch_unknown_3m']) for x,y in zip(ref,field)),'405 outcomes, original grid gaps, unknown flags')
def status(parts):
    if len(parts)==2:return parts[1]
    assert len(parts)==17
    return 'failed' if parts[9]=='0' else 'slow' if parts[10]=='1' else 'normal'
a=[line.split() for line in (tmp/'reference.out').read_text().splitlines()]
check(len(a)==len(old)==3134 and all(status(p)==r['result'] for p,r in zip(a,old)),'3134 stock binary statuses before and after instrumentation')
check([int(float(x['stamp_or_bar'])) for x in old if x['dataset']=='short' and x['result']=='slow']==json.loads((here.parent/'w2_curve_20261213/review_bypass.json').read_text())['recovered_stamps_or_ids'],'original 19 bypass IDs')
hist=[x for x in old if x['dataset']=='history']
for info in json.loads((here.parent/'w2_curve_20261213/review_local.json').read_text()):
    bag=Path(info['source'])
    if not bag.is_absolute() or not info['evaluated']:continue
    matches=[x for x in hist if x['source']==bag.stem and x['result'] in ('failed','normal','slow')]
    check(len(matches)==info['evaluated'] and sum(x['result']=='normal' for x in matches)==info['baseline'],bag.stem)
stats=Counter()
for file,base in [('fresh.out',field),('history.out',old)]:
    with (tmp/file).open() as f:
        for r in base:
            v=[next(f).split() for _ in range(3)]
            for x,y in [(0,1),(1,2)]:
                if all(v[m][2] in ('normal','slow') for m in (x,y)):
                    stats[r['dataset'],x,y,'comparable']+=1
                    if v[x][72:]!=v[y][72:]:stats[r['dataset'],x,y,'different']+=1
wall=read(here/'walls.csv')
for j in (1,2):
    check(all(x['turn']==y['turn'] for x,y in zip(wall[:854],wall[854*j:854*(j+1)])),f'mode {j} identical 180 degree sweep')
for key,value in sorted(stats.items()):checks.append(' '.join(map(str,key))+' '+str(value))
(here/'verification.txt').write_text('\n'.join(checks)+'\n')
print('\n'.join(checks))
