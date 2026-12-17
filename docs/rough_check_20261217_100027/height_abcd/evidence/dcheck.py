from run import *
x=i[(i[:,0]>5+t)&(i[:,0]<25+t)]
acc=x[:,6:9].mean(0)
# no GNSS height or position. Estimate from 5..495s only using checks.py.
acc[:2]-=[.09156,.09212]
r,p=np.arctan2(acc[1],acc[2]),-np.arctan2(acc[0],np.linalg.norm(acc[1:]))
d=w/'Dcheck';d.mkdir()
env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='148',OMP_NUM_THREADS='4',OPENBLAS_NUM_THREADS='1',FASTLIO_OUTPUT_DIR=str(d),FASTLIO_MAP_TRACE=str(d/'trajectory_map.csv'),ROS_LOG_DIR=str(d/'roslog'),TEST_R=str(r),TEST_P=str(p))
with (d/'run.log').open('w') as out:
 subprocess.run([str(w/'mapper'),'--ros-args','--params-file',str(w/'params.yaml')],cwd=d,stdout=out,stderr=subprocess.STDOUT,env=env,check=True)
