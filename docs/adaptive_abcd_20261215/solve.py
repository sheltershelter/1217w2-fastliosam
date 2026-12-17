from pathlib import Path
import numpy as np,sys,os,json,subprocess
H=Path(os.environ['H']);O=Path(__file__).parent
for run in sys.argv[1:]:
 d=H/run;meta=json.load(open(d/'frames.json'))
 cmd=[H/'planner/curve_replay','--ros-args','--params-file',O/'frozen.yaml','-p','use_sim_time:=true','-r','/local_planning/obstacle_speed_limit:=/abcd_offline/unconnected','--log-level','error']
 with open(d/'solve.out','w') as stdout,open(d/'solve.err','w') as stderr:
  proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,env=dict(os.environ,ROS_DOMAIN_ID='197'),stdout=stdout,stderr=stderr)
  count=0
  for key,m in meta.items():
   if not m['path']:continue
   with np.load(d/(key+'.npz')) as v:
    for j,label in enumerate('ABCD'):
     if run=='guard' and label!='C':continue;
     nx,ny,l,b=m['shapes'][j]
     head=[count,*m['pose'],nx,ny,float(np.float32(.3)),l*.3,b*.3,len(m['path']),*np.ravel(m['path'])]
     grid=v[label];normal=v[label+'n']
     proc.stdin.write((' '.join(map(str,head))+' ').encode())
     proc.stdin.write((' '.join(map(str,grid.ravel().tolist()))+' ').encode())
     proc.stdin.write((' '.join(map(str,np.nan_to_num(normal,nan=-3).ravel().tolist()))+'\n').encode())
     count+=1
  proc.stdin.close()
  assert proc.wait()==0
 assert len(open(d/'solve.out').readlines())==count
 print(run,count,flush=True)
