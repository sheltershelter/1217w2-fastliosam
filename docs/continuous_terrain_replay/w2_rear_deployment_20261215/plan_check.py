from pathlib import Path
import sys, subprocess, os
import numpy as np
work=Path(sys.argv[1])
ref=Path(sys.argv[2])
dest=Path(__file__).resolve().parent
source=dest.parent/'w2_blind_history_20261215'
real=np.load(work/'map_ab.npz')
before=np.load(ref/'main_ab.npz')
assert np.array_equal(real['t'],before['t'])
np.savez(work/'main_ab.npz',t=real['t'],base=before['base'],grids=real['maps'][:,0,0][None])
s=(source/'planning.py').read_text().replace("labels=['strict','fresh','remembered','stable']","labels=['deployed']")
s=s.replace("write('planning.csv',records)","write(str(Path(__file__).parent/'planning.csv'),records)")
s=s.replace("str(r.CONFIG)","sys.argv[3]")
(work/'planner.py').write_text(s)
subprocess.run([sys.executable,work/'planner.py',work,sys.argv[3],sys.argv[4]],check=True,
               env=dict(os.environ,ROS_DOMAIN_ID='197',PYTHONPATH=str(source)+':'+os.environ['PYTHONPATH']))
