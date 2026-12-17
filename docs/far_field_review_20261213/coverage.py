"""Read-only diagnostic for the two Dec 10 Fairy XYZIRT bags. Run with Python, numpy, scipy."""
from pathlib import Path
import json
import sqlite3
import struct
import numpy as np
from scipy.spatial import cKDTree

root = Path(__file__).resolve().parents[2]
for run in ('1059', '1118'):
    values = []
    frames = 0
    for file in sorted((root / 'bags' / ('mapping_2026-12-10_' + run)).glob('*.db3')):
        con = sqlite3.connect(file.as_uri() + '?mode=ro', uri=True)
        ids = con.execute("SELECT id FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name='/rslidar_points_fairy') ORDER BY timestamp").fetchall()
        for i, key in enumerate(ids):
            if (frames+i) % 10:
                continue
            data, = con.execute('SELECT data FROM messages WHERE id=?', key).fetchone()
            # Known little endian CDR layout, header and fields for these bags only.
            assert data[:2] == b'\x00\x01' and data[16:28] == b'rslidar_link'
            assert struct.unpack_from('<III', data, 188) == (26, 1248, len(data)-201)
            xyz = np.ndarray(((len(data)-201)//26, 3), '<f4', data, 200, (26,4)).astype(float)
            xyz += [-.003, 0, .5525]
            x,y,z = xyz.T
            xyz = xyz[(x>4.6)&(x<30.4)&(abs(y)<2.4)&(z<10)&np.isfinite(z)]
            counts = cKDTree(xyz).query_ball_point(xyz, .3, return_length=True)
            x,y,z = xyz.T
            row = []
            for lo,hi in [(5,10),(10,15),(15,20),(20,25),(25,30)]:
                inside = (x>=lo)&(x<hi)&(y>=-2)&(y<2)
                for mask in (inside, inside & (counts>=6)):
                    row.append(len(np.unique(np.floor(xyz[mask,:2]), axis=0))/20)
            values.append(row)
        frames += len(ids)
        con.close()
    assert values
    print(json.dumps(dict(run=run, total=frames, samples=len(values),
        columns='5m bins from x=5 to 30, each [raw, pooled_radius], percent',
        mean_pct=np.round(np.mean(values,axis=0).reshape(-1,2)*100,2).tolist(),
        zero_pct=np.round(np.mean(np.array(values)==0,axis=0).reshape(-1,2)*100,2).tolist())))
