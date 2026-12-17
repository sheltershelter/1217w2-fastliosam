import numpy as np,collections,sys
np.set_printoptions(precision=5,suppress=True)
t=1797478432.500868805
def q(x):return np.percentile(x,[0,50,95,99,100])
def stat(n,a):
 x=a[:,0]/1e9;d=np.diff(x)
 print(n,len(a),'range',np.round([x[0]-t,x[-1]-t],4),'dt',q(d),'<=0',sum(d<=0),'lag ms',q((a[:,1]-a[:,0])/1e6),'gaps >1',sum(d>1))
 if n=='raw_data': 
  r=np.array([[x[j]-t,x[j+1]-t,d[j]] for j in np.where(d>1)[0]]);print(r);np.savetxt('imu_gaps.csv',r,delimiter=',',header='start_s,end_s,interval_s',comments='',fmt='%.5f')
f=np.load('field.npz')
for n in ['points_fairy','raw','gnss','raw_data','odom_by_imu_gnss']:
 if n in f:stat(n,f[n])
l=f['rslidar_points_fairy'];stat('lidar',l);h=l[:,0]/1e9
p=f['pts']; print('point count, bad timestamps, scan span, begin-header, inter-scan',q(p[:,0]),np.sum(p[:,0]-p[:,1]),q(p[:,3]-p[:,2]),q(p[:,2]-h),q(p[1:,2]-p[:-1,3]))
r=f['rawstate'];u=r[:,0]-t;d=np.diff(u);print('state',r.shape,q(d),sum(d>.02),sum(d<=0),np.isfinite(r).all(0)); print('dev',r[[0,-1],-2:]);print('sys',collections.Counter(r[:,2]))
print('imu min max',r[:,11:17].min(0),r[:,11:17].max(0))
s=r[:,3].astype(int)
for name,v in [('fix',(s>>4)&15),('nav',s&2)]:
 j=np.r_[0,np.where(np.diff(v)!=0)[0]+1,len(v)]
 print(name,collections.Counter(v),len(j),[(round(u[a],3),round(u[b-1],3),v[a]) for a,b in zip(j,j[1:]) if b-a>50][:35])
for a,b in [(0,7.5),(7.6,100),(100,444),(444,554),(555,597)]:
 m=r[(u>=a)&(u<b)];print(a,b,len(m),'nav',np.mean((m[:,3].astype(int)&2)>0),'sigma',np.median(m[:,5:8],0),'std',m[:,11:17].std(0),'constant',sum(np.all(np.diff(m[:,11:17],axis=0)==0,1)))
print('heading bad',np.sum(f['std'][:,1]>.017453))
if len(sys.argv)<2:quit()
c=np.load('camera.npz')
for n in ['compressed','camera_info']:stat(n,c[n])
im=c['img'];print('image',np.unique(im[:,1:],axis=0,return_counts=True))
c1=c['compressed'][:,0];c2=c['camera_info'][:,0];print('diff info only',len(np.setdiff1d(c2,c1)),'img only',len(np.setdiff1d(c1,c2)))
for n in ['compressed','camera_info']:
 d=np.diff(c[n][:,0])/1e9;print(n,'>50,100ms',sum(d>.05),sum(d>.1))
C=c1/1e9
for k,L in [('start',h),('center',p[:,2:4].mean(1))]:
 m=(L>=C[0])&(L<=C[-1]);idx=np.searchsorted(C,L[m]);delta=np.minimum(abs(C[idx]-L[m]),abs(C[idx-1]-L[m]));print(k,'n match',sum(m),'time overlap',min(C[-1],L[-1])-max(C[0],L[0]),'offset edges',L[0]-C[0],L[-1]-C[-1],'ms',q(delta*1000),'>50ms',sum(delta>.05))
print('img info match within field',sum((c2>=l[0,0])&(c2<=l[-1,0])),sum((c1>=l[0,0])&(c1<=l[-1,0])))
