"""Read only the five nonempty split files in the prior evaluation, with no bag publishing."""
import sys,csv,json
from pathlib import Path
from collections import Counter
here=Path(__file__).resolve().parent
old=here.parent/'w2_curve_20261213'
sys.path.insert(0,str(old))
from short_bypass import short_routes
from local import frames,obstacles
tmp=Path(sys.argv[1])
def write(group,family,rows):
    n=0
    for row in rows:
        i=len(meta)
        meta.append((i,group,family,float(row[0])))
        print(i,*row[1:],file=out)
        n+=1
    return n
meta=[]
with (tmp/'old_inputs.txt').open('w') as out:
    assert write('short','short',short_routes())==96
    assert write('control','bars',obstacles())==88
    for rec in json.loads((old/'review_local.json').read_text()):
        src=Path(rec['source'])
        if not src.is_absolute() or not rec['evaluated']:continue
        if not src.is_file():
            src=Path('/home/shelter/data/.Trash-1000/files/bags')/src.parent.name/src.name
        assert src.is_file(),src
        n=write('history',src.stem,frames(src,Counter()))
        print(src.stem,n,flush=True)
        assert n==rec['paired']
with (tmp/'old_meta.csv').open('w') as f:csv.writer(f).writerows(meta)
