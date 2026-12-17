from analyze import *
import pickle,numpy as np,itertools,csv
H=Path(sys.argv[1])
def load(n):
 with (H/('_'+n.replace('/','_')+'.bin')).open('rb') as f:return pickle.load(f)
def js(n):return [(json.loads(m.data)['stamp_ns']/1e9,json.loads(m.data)) for rx,m in load(n)]
goals=load('move_base_simple/goal')
nd=load('ndt_out/ndt_pose');wheel=load('chassis/measured_twist');cmd=load('cmd_vel')
gr=load('grid_cost_map/local_occupancy_grid_map')
modes=[(ts(m.issued_at),m)for rx,m in load('local_planning/navigation_fallback')]
paths=load('global_planning/path')
met=js('tracking/metrics')
def xy(p):return np.array([p.position.x,p.position.y])
def pos(t):return last(nd,t)[1].pose
def groups():
 for i,(t,g) in enumerate(goals,1):
  end=goals[i][0] if i<len(goals) else met[-1][0]+.001
  yield i,t,end,g
