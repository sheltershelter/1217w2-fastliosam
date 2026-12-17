"""Exercise frame voting only. Ground is fixed at zero and supplied, not estimated."""
import numpy as np
from rules import votes
def run(label,h,expected,frames=20,eligible=20,hits=10,slope=0,pit=0,exclude=False):
    k=np.zeros(frames,int)
    mask=np.ones(frames,bool)
    event=np.arange(frames)<hits
    removed=exclude&event
    n=np.where(np.arange(frames)<eligible,3,1)
    hi=np.where(event,h,0.)
    mn=np.where(event,-pit,0.)
    ref=np.zeros(1)
    pos,neg=votes(k,mask,removed,n,hi,mn,ref,ref,1)
    current=(int(pos[0]),int(neg[0]))
    old=mask&~removed
    def check(m):
        return int(m.sum()>=max(3,old.sum()*.25))
    before=(check(old&(n>=2)&(hi>=.16+.1*np.tan(np.deg2rad(slope)))&(hi<=.8)),check(old&(mn<-.18)))
    print(label,before,current)
    assert current==expected,label
for h in [.16,.18,.20,.22]:
    run(f'sparse_{h}',h,(1,0),eligible=8,hits=4)
    run(f'slope_{h}',h,(1,0),slope=8.53)
run('15cm',.15,(0,0))
run('single_frame',.3,(0,0),hits=1)
run('single_point',.3,(0,0),eligible=0)
run('two_frames',.25,(0,0),eligible=3,hits=2)
run('under_25pct',.21,(0,0),hits=4)
run('overhead',1.1,(0,0))
run('pit_20cm',0,(0,1),pit=.2)
run('follower_over_pit',.6,(0,1),pit=.2,exclude=True)
run('flat_under_follower',.6,(0,0),exclude=True)
run('slope_surface_only',.1*np.tan(np.deg2rad(12)),(0,0),slope=12)
