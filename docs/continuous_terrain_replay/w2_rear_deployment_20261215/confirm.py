"""Check the exact staged and installed grid_cost_map binaries against the disabled control."""
import csv, sys, json, datetime
from pathlib import Path
import numpy as np

folder=Path(__file__).resolve().parent
work=Path(sys.argv[1])
previous=folder.parent/'w2_blind_history_20261215'
def load(name):
    with np.load(work/name/'map_ab.npz') as d:
        assert len(d['t'])==636 and d['maps'].shape==(636,1,2,100,100)
        return d['t'], d['maps'][:,0]
t,base=load('control')
s,candidate=load('stage')
u,no_lidar=load('no_lidar_tf')
assert np.array_equal(t,s) and np.array_equal(t,u)
assert 'Rear prior retained=' not in (work/'no_lidar_tf/gated.log').read_text()
def read(csv_path):
    with csv_path.open() as f:return list(csv.DictReader(f))
stamp={datetime.datetime.fromtimestamp(n/1e9,datetime.timezone(datetime.timedelta(hours=8))).strftime('%H:%M:%S.%f')[:-3]:i for i,n in enumerate(t)}
diff=base!=candidate
assert np.array_equal(base[base>=0],candidate[base>=0])
assert np.all((candidate[diff]>=0)&(candidate[diff]<=50))
assert np.array_equal(base>=99,candidate>=99)
mask=diff[:,0]
ref=np.zeros_like(mask)
for r in read(previous/'main.csv'):
    if int(r['stable']):ref[stamp[r['time']],int(r['row']),int(r['col'])]=True
assert mask.any() and not np.any(mask&~ref)
b=mask[:,51,47]
n=sum(int(b[stamp[r['stamp']]]) for r in read(previous/'paths160.csv'))
report=dict(frames=len(t),changed=int(mask.sum()),shadow_only=int((ref&~mask).sum()),
    B=int(b.sum()),B_paths=n,hard_changed=int(np.sum((base>=99)!=(candidate>=99))),
    no_lidar_retained=0,no_lidar_vs_control=int(np.sum(no_lidar!=base)))
if '--installed' in sys.argv:
    q,installed=load('installed')
    assert np.array_equal(t,q) and np.array_equal(installed,candidate)
    assert 'Startup gate=1 rear history review=1 (5 scans)' in (work/'installed/gated.log').read_text()
    report.update(installed_vs_stage=int(np.sum(installed!=candidate)))
    (folder/'verified.json').write_text(json.dumps(report,indent=2)+'\n')
print(report)
