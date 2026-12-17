"""Recheck the ROS global paths against the 16:08 fixture independently."""
import json
from pathlib import Path
import sys
import cv2
import numpy as np
from scipy.ndimage import map_coordinates

root=Path(__file__).resolve().parents[3]
w=Path(sys.argv[1])
f=cv2.FileStorage(str(root/'src/planning/global_planning/test/field1608.yml.gz'),cv2.FILE_STORAGE_READ)
grid=f.getNode('cost').mat()
poses=f.getNode('poses').mat()
res=f.getNode('resolution').real()
origin=np.array([f.getNode(k).real() for k in ('ox','oy')])
f.release()
distance=cv2.distanceTransform((grid<99).astype('uint8'),cv2.DIST_L2,cv2.DIST_MASK_PRECISE)*res
norm=lambda x: np.linalg.norm(x,axis=-1)
report={}
for label in ('baseline','soft','corridor','both'):
    rows=json.loads((w/label/'node_paths.json').read_text())
    assert len(rows)==15
    paths={}
    for case in rows:
        if not case['xy']:
            continue
        idx=case['id']
        p=np.array(case['xy'])
        assert np.max(norm(p[[0,-1]]-poses[idx-1,:].reshape(2,3)[:,:2])) < 1e-5
        v=np.diff(p,axis=0)
        u,b=v[:-1],v[1:]
        k=2*np.abs(u[:,0]*b[:,1]-u[:,1]*b[:,0])/(norm(u)*norm(b)*norm(u+b))
        assert np.all(np.isfinite(k))
        samples=(p[:-1,None,:]+v[:,None,:]*np.linspace(0,1,201)[None,:,None]).reshape(-1,2)
        uv=(samples-origin)/res
        assert np.all(uv>=0) and np.all(uv<grid.shape[::-1])
        x,y=np.floor(uv).astype(int).T
        cell=float(distance[y,x].min())
        interp=float(map_coordinates(distance,(uv[:,::-1]-.5).T,order=1,mode='nearest').min())
        if label!='baseline':
            assert np.all((u*b).sum(axis=1)>0), ('cusp',label,idx)
            # This fixture has strict alternatives for the corridor-only run.
            assert cell>=.65 and interp>=.65 and max(k)<=(.5 if label=='corridor' else 1.2)
        paths[idx]=dict(points=len(p),length_m=round(float(norm(v).sum()),4),
                         grid_m=round(cell,5),interp_m=round(interp,5),peak_k=round(float(k.max()),6))
    report[label]=paths
    print(label,len(paths),[paths.get(i) for i in (10,11,12)])
assert set(report['baseline'])<=set(report['corridor'])
assert set(report['baseline'])<=set(report['soft'])
assert set(report['corridor'])<=set(report['both'])
(w/'global.json').write_text(json.dumps(report,indent=2)+'\n')
