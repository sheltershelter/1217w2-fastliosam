"""Score retained W2 ground in the same 4 m route segments as non-ground."""
import json
from pathlib import Path
import sys

import numpy as np

from compare_w2 import HISTORY, GRID, LABELS, OUT, cells, shared_poses, transform_ground, zone_grid
from diagnose_pose_components import BAGS, PITCH, stations


def main():
    trial=Path(sys.argv[1])
    prior=json.loads((HISTORY/'report.json').read_text())
    baseline={r['run']:r for r in prior['runs']}
    position_report=json.loads((OUT/'pose_component_diagnosis.json').read_text())
    out={}
    for run in BAGS:
        work=trial/run
        frame_index=np.load(work/'index.npy')
        ground=np.memmap(work/'ground.xyz',dtype='<f4',mode='r').reshape(-1,3)
        fi,t0,t,p,r,_,path,rough,pivot,_=shared_poses(run,frame_index,baseline[run])
        route,_,route_distance=stations(path,(t-t0)*1e-9,pivot)
        # Same 4 m station axis and rough sections; within 0.8 m of the route
        # as in the main whole-corridor W2 ground comparison.
        zone=zone_grid(path[rough,:2])
        ids=np.repeat(np.arange(len(fi),dtype=np.int32),frame_index[fi,4])
        thickness=[cells(transform_ground(ground,frame_index,fi,rot,pose),ids,zone)[0]
                   for pose,rot in zip(p,r)]
        common=np.array(sorted(thickness[0].keys() & thickness[1].keys()))
        xy=(np.column_stack(np.unravel_index(common,zone[1].shape))+zone[0]+.5)*GRID
        station=(route_distance[route.query(xy)[1]]//PITCH).astype(int)
        rows=[]
        for n in sorted(set(station)):
            keys=common[station==n]
            if len(keys)<10:
                continue
            s=next((s for s in position_report['runs'][run]['native_density']['segments'] if s['station']==n),None)
            rows.append({'station':int(n),'outbound_station_m':[float(n*PITCH),float((n+1)*PITCH)],
                         'common_ground_cells':len(keys),
                         'ground_thickness_p95_cm':{label:100*float(np.percentile([x[k] for k in keys],95))
                                                    for label,x in zip(LABELS,thickness)},
                         'non_ground_overlap_p95_cm':{'LeGO-LOAM':s['lego_cm'],'FAST-LIO2':s['fastlio_cm']} if s else None})
        out[run]=rows
        hot=sorted(position_report['runs'][run]['native_density']['segments'],key=lambda s:s['increase_cm'],reverse=True)[:4]
        chosen={s['station'] for s in hot}
        print(run,[row for row in rows if row['station'] in chosen],flush=True)
    (OUT/'ground_at_diagnosed_segments.json').write_text(json.dumps(out,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
