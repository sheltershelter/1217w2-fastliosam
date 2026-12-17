from gravity import *
def investigate():
 x=tr(a);k=key(a);P=k[:,1:4];T=k[:,0];d=err(T,P);u=T-t
 # Sensitivity to assumed offset from tracked origin, attitude poses Z component
 rows=Rot.from_euler('xyz',k[:,4:7]).as_matrix()[:,2,:]
 print('lever arm 0.5m sensitivity, projected slopes matrix')
 F=design(P)
 L=np.linalg.lstsq(F,rows-rows[0],rcond=None)[0][:2,:]
 print(L,np.rad2deg(np.linalg.norm(L,2)*.5))
 print('sensor state:')
 for start,end in [(5,25),(65,85),(130,150),(600,640)]:
  m=window(i,start,end)
  acc=m[:,6:9].mean(0)
  R=Rot.from_quat(m[:,2:6]).as_euler('xyz').mean(0)
  print(start,end,np.linalg.norm(acc),np.rad2deg(R[:2]),'acc - expected from ins',acc-np.linalg.norm(acc)*Rot.from_euler('xyz',R).as_matrix()[2])
 print('time split slopes')
 for l,h in [(0,496),(0,516),(250,515),(0,590)]:
  sel=(u>=l)&(u<h);b=solve(P[sel],d[sel]);print(l,h,sel.sum(),b,angle(b))
 # GNSS-free inertial diagnostic: laser trajectory velocities estimated centrally +/- 0.5s, direction from pose
 for start,end in [(5,645),(175,585),(5,495),(175,495),(175,515),(5,515)]:
  q=window(raw,start-1,end+1);ts=q[:,0];acc=q[:,6:9]*[1,-1,-1]
  R=Slerp(x[:,0],Rot.from_quat(x[:,4:]))(ts).as_matrix()
  uv=np.arange(start,end+1,10)+t
  V=(inter(x,uv+.5)-inter(x,uv-.5))[:,:3]
  rows=[];obs=[]
  for j in range(len(uv)-1):
   l,h=np.searchsorted(ts,uv[j:j+2]);m=slice(l,h+1);dt=ts[h]-ts[l]
   rows.append(np.c_[np.eye(3),np.trapz(R[m],ts[m],axis=0)[:,:2]/dt])
   obs.append((np.trapz((R[m]@acc[m,:,None])[:,:,0],ts[m],axis=0)-V[j+1]+V[j])/dt)
  H=np.vstack(rows);y=np.hstack(obs);fit=np.linalg.lstsq(H,y,rcond=None)[0];b=-fit[:2]/fit[2]
  print('no gnss',start,end,'v',fit,'slope',b,'angle',angle(b),'rmse',stats(err(T,rotation(b).apply(P)))[0],'cond',np.linalg.cond(H))
if __name__=='__main__':
 np.set_printoptions(precision=5,suppress=True);investigate()
