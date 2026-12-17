"""Read-only counterfactual for the two previously audited groups of 6 points."""
import json
import numpy as np
import replay

POINTS = {a['sec']:np.array(a['points_veh_xyzi'])
          for a in json.loads((replay.HERE/'returns.json').read_text())['events']}
assert set(POINTS)=={147.570031,149.069446}


class CableComparison(replay.Bag):
    def read(self, name, lo=None):
        for rx, msg in super().read(name,lo):
            if name in replay.TOPICS[1:]:
                sec=self.rel(replay.ns(msg.header.stamp))
                if sec in POINTS:
                    assert msg.height==1 and msg.width*msg.point_step==msg.row_step==len(msg.data)
                    assert not msg.is_bigendian
                    assert [(f.name,f.offset) for f in msg.fields[:4]]==[('x',0),('y',4),('z',8),('intensity',16)]
                    p=np.frombuffer(msg.data,'<f4').reshape(-1,msg.point_step//4)
                    xyzi=p[:,[0,1,2,4]]
                    hit=np.zeros(len(p),dtype=bool)
                    for pt in POINTS[sec]:
                        match=np.all(abs(xyzi-pt)<1e-6,axis=1)
                        assert match.sum()==1
                        hit |= match
                    assert hit.sum()==6
                    msg.data=p[~hit].tobytes()
                    msg.width-=6
                    msg.row_step=msg.width*msg.point_step
            yield rx,msg


if __name__=='__main__':
    replay.Bag=CableComparison
    replay.main()
