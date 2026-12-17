"""Pair P1-recorded scenes with timestamp- and cell-aligned uninflated terrain, never erode occupancy."""
from pathlib import Path
import sys,math,csv,json
import numpy as np
here=Path(__file__).resolve().parent
root=here.parent
for sub in ['w2_curve_20261213','w2_clearance_20261214']:
    sys.path.insert(0,str(root/sub))
from replay import frames,lines,rotation,yaw,wrap,fmt
from local import Bag,ns
from scipy.ndimage import binary_dilation
def match(a,b):
    # input layer includes additional front cells, inserted after inflation
    if a.shape!=(100,100) or b.shape!=a.shape:return False
    return not (np.any((b>=99)&(a<99)) or np.any((a>=99)&~binary_dilation(b>=99))
        or np.any((a<0)&(b>=0)))
def native(terrain):
    return np.where(np.isfinite(terrain),np.floor(terrain*np.float32(100)+np.float32(.5)),-1).astype(np.int8)
def raw_history():
    slots={}; diag=[]
    for a in json.loads((root/'w2_curve_20261213/review_local.json').read_text()):
        src=Path(a['source'])
        if not src.is_absolute() or not a['evaluated']:continue
        if not src.is_file():src=Path('/home/shelter/data/.Trash-1000/files/bags')/src.parent.name/src.name
        bag=Bag(src)
        collection={}; bad=0; status='missing'
        if '/grid_cost_map/local_grid_map' in bag.topics:
            maps={ns(m.header.stamp):np.array(m.data).reshape(100,100) for _,m in bag.read('/grid_cost_map/local_occupancy_grid_map')}
            for _,m in bag.read('/grid_cost_map/local_grid_map'):
                st=ns(m.header.stamp)
                if st not in maps:continue
                assert m.header.frame_id=='veh' and m.outer_start_index==m.inner_start_index==0
                assert m.info.resolution==.3 and m.info.pose.position.x==m.info.pose.position.y==0
                assert m.data[0].layout.dim[0].label=='column_index'
                cost=native(np.asarray(m.data[m.layers.index('traversability')].data).reshape(100,100)[::-1,::-1])
                bad+=int(not match(maps[st],cost))
                if 'terrain_observation_count' not in m.layers:
                    status='legacy';continue
                status='paired'
                assert match(maps[st],cost)
                k=bag.rel(st)
                assert k not in collection
                collection[k]=(maps[st],cost)
        slots[src.stem]=(status,collection)
        diag.append(dict(bag=src.stem,layer=status,bad_pairs=bad,paired_grid_stamps=len(collection)))
        bag.conn.close()
    (here/'layers.json').write_text(json.dumps(diag,indent=2)+'\n')
    return slots
def main(tmp):
    field=[]
    # Save original stationary-map coordinates for the independent distance query.
    for idx,stamp,sub,tr,a,b,n,c,g,xy,v,p,res in frames():
        assert match(a,b)
        delta=rotation(yaw(tr.rotation)).T@(c-[tr.translation.x,tr.translation.y])
        for rem in (15,10,5,0,-5):
            angle=math.remainder(g-math.copysign(1,wrap(g-v[2]))*math.radians(rem),math.tau)
            field.append((idx,stamp,rem,delta,angle-yaw(tr.rotation),b))
    with (tmp/'p2_field.txt').open('w') as f:
        for i,(meta,line) in enumerate(lines()):
            idx,stamp,rem,t,da,b=field[i]
            assert (idx,stamp,rem)==(meta[0],meta[1],meta[3])
            print(i,line,1,*t,da,*b.ravel().tolist(),file=f)
    assert i+1==405
    slots=raw_history()
    matrix=[]; paired={}
    with (tmp/'old_inputs.txt').open() as inp,(tmp/'p2_other.txt').open('w') as out:
        for line,(i,group,family,key) in zip(inp,csv.reader((tmp/'old_meta.csv').open()),strict=True):
            hdr=line.split()
            assert int(hdr[0])==int(i)
            a=np.array(hdr[-10000:],dtype=np.int8).reshape(100,100)
            assert int(hdr[6])==int(hdr[7])==100 and abs(float(hdr[8])-.3)<1e-6 and float(hdr[9])==float(hdr[10])==-15
            status='synthetic'
            if group=='history':
                status,collection=slots[family]
                if status=='paired':
                    original,b=collection[float(key)]
                    assert np.array_equal(a,original)
                else:b=a
            else:b=a
            enabled=status in ('synthetic','paired')
            if enabled:
                paired[int(i)]=b
                print(line.rstrip(),1,*b.ravel().tolist(),1,0,0,0,*b.ravel().tolist(),file=out)
            else:print(line.rstrip(),0,file=out)
            matrix.append((i,group,family,key,status))
    print('field',len(field),'other paired',len(paired),'all',len(matrix))
    with (tmp/'paired.csv').open('w') as f:csv.writer(f).writerows(matrix)
    np.savez_compressed(tmp/'actual.npz',**{str(k):v for k,v in paired.items()})
if __name__=='__main__':main(Path(sys.argv[1]))
