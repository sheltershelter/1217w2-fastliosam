import numpy as np,os,subprocess,pathlib,concurrent.futures,sys
from scipy.spatial.transform import Rotation
w=pathlib.Path(os.environ['W']);z=np.load(w/'a.npz');i=z['i'];t=z['t']
def run(n):
 id=['A','C','D1','D2','D3','E'].index(n)
 a={'D2':65,'D3':130}.get(n,5)
 x=i[(i[:,0]>a+t)&(i[:,0]<a+t+20)]
 acc=x[:,6:9].mean(0)
 r,p=np.arctan2(acc[1],acc[2]),-np.arctan2(acc[0],np.linalg.norm(acc[1:]))
 if n=='C':r,p=Rotation.from_quat(x[:,2:6]).as_euler('xyz').mean(0)[:2]
 d=w/n;d.mkdir(exist_ok=False)
 env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID=str(141+id),OMP_NUM_THREADS='4',OPENBLAS_NUM_THREADS='1',FASTLIO_OUTPUT_DIR=str(d),FASTLIO_MAP_TRACE=str(d/'trajectory_map.csv'),ROS_LOG_DIR=str(d/'roslog'))
 if n!='A':env.update(TEST_R=str(r),TEST_P=str(p))
 with (d/'run.log').open('w') as out:
  code=subprocess.call([str(w/'mapper'),'--ros-args','--params-file',str(w/'params.yaml')],cwd=d,stdout=out,stderr=subprocess.STDOUT,env=env)
 print(n,code,flush=True)
with concurrent.futures.ThreadPoolExecutor(3) as pool:list(pool.map(run,sys.argv[1:]))
