from gravity import *
import csv,shutil
np.set_printoptions(precision=5,suppress=True)
cases=['ref','A','B','C','D1','D2','D3','Dcheck']
T=key(a)[:,0]; split=202
def evaluate(n):
 f=loc(n);kk=key(f);x=tr(f if n in ['ref','B'] else w/n)
 assert np.all(np.isfinite(kk)) and np.all(np.isfinite(x)) and np.all(np.diff(x[:,0])>0) and np.all(np.diff(kk[:,0])>0)
 P=kk[:,1:4];u=kk[:,0];m=u>T[split-1];p=inter(x,T)[:,:3]
 d=err(u,P);e=err(T,p);s=report(u,P);b=s[:3];fitres=d-design(P)@b
 out=dict(case=n,frames=len(x),keyframes=len(u),roll0_deg=np.rad2deg(kk[0,4]),pitch0_deg=np.rad2deg(kk[0,5]),slope_x=b[0],slope_y=b[1],intercept_m=b[2],tilt_deg=s[3],rmse_m=s[4],p95_m=s[5],max_m=s[6],end_m=s[7],detrended_rmse_m=s[8],detrended_p95_m=s[9],late_own_rmse_m=stats(d[m])[0],late_common_rmse_m=stats(e[split:])[0],common_rmse_m=stats(e)[0],common_tilt_deg=report(T,p)[3],common_z_range=np.ptp(p[:,2]),z_max_delta_to_ref=max(abs(p[:,2]-inter(tr(a),T)[:,2])))
 if n not in ['ref','B']:
  y=np.loadtxt(w/n/'filter.csv',delimiter=',')
  assert len(y)==len(x)
  for l,h in [(130,150),(600,640)]:
   filt=window(y,l,h);v=np.median(filt[:,1:4],axis=0)
   for j,c in enumerate('xyz'):out['ba_'+c+'_'+str(l)]=v[j]
  out['front_tilt_deg']=report(T,inter(y,T)[:,[0,1,6]]*np.array([0,0,1])+np.c_[p[:,:2],np.zeros(len(T))])[3]
  out['max_dt_s']=np.max(np.diff(x[:,0]));out['max_graph_delta_z_m']=max(abs(y[:,7]-x[:,3]))
  # fit a single 3D rigid map-to-map transform at common timestamps
  q=inter(tr(a),T)[:,:3];v=q-q.mean(0);u0=p-p.mean(0);R,_=Rot.align_vectors(u0,v)
  out['rigid3_residual_m']=np.sqrt(np.mean(np.sum((u0-R.apply(v))**2,axis=1)))
  out['z_rigid_residual_m']=stats(u0[:,2]-R.apply(v)[:,2])[0]
 return out,e
if __name__=='__main__':
 rows=[];errors=[]
 for n in cases:
  if not (loc(n)/'global.pcd').exists():continue
  u,ee=evaluate(n);rows.append(u);errors.append(ee)
  print(n,*(round(u[c],5) for c in ('keyframes','roll0_deg','pitch0_deg','slope_x','slope_y','tilt_deg','rmse_m','late_common_rmse_m','detrended_rmse_m','end_m')))
  if n not in ['ref','B']:print('front',u['front_tilt_deg'],u['max_graph_delta_z_m'],'rigid',u['rigid3_residual_m'],u['z_rigid_residual_m'],'acc',*(round(u[c],5) for c in u if c.startswith('ba_')))
 with (o/'metrics.csv').open('w') as file:
  out=csv.DictWriter(file,fieldnames=list(dict.fromkeys(c for row in rows for c in row)));out.writeheader();out.writerows(rows)
 np.savetxt(o/'common_errors.csv',np.c_[T-t,np.transpose(errors)],fmt='%.8f',header='seconds,'+','.join(r['case'] for r in rows),comments='',delimiter=',')
