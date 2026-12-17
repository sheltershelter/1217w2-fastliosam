"""Synthetic bars followed by a short return to center, separate from bag data."""
import json
import sys
from pathlib import Path
import numpy as np
from local import run

def short_routes():
    for length in (4.,5.,6.,7.):
        points=[(float(x),0.) for x in np.arange(-1,length+.01,.25)]
        for half in (1,2,3):
            for col in range(54,62):
                grid=np.zeros((100,100),dtype=int)
                grid[50-half:50+half,col]=100
                yield (int(1000*length)+100*half+col,0,0,0,0,0,100,100,.3,-15,-15,
                       len(points),*np.ravel(points),*grid.ravel().tolist())

if __name__=='__main__':
    w=Path(sys.argv[1])
    report=run(w,None,'short_bypass',short_routes)
    assert report['recovered']>0 and report['unchanged_failures']>0
    (w/'bypass.json').write_text(json.dumps(report,indent=2)+'\n')
