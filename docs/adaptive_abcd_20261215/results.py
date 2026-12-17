from measure import *
def planner(k):
 d=H/k;meta=json.load(open(d/'frames.json'))
 solves=iter(open(d/'solve.out'));rows=[];prev={};i=0
 for t,m in meta.items():
  if not m['path']:continue
  for j in 'ABCD':
   raw=next(solves).split();assert int(raw[0])==i;i+=1
   if raw[1]=='short':raw.insert(1,'0')
   state=raw[2];ok=state=='ok';used=ok or state=='empty'
   path=np.array(raw[7:],float).reshape(-1,2) if ok else np.empty((0,2))
   speed=float(raw[6]) if ok else 0.
   if j=='A':ref=path;status=state;v=speed;refcnt=int(raw[3]) if used else 0
   dif=float(np.max(np.linalg.norm(ref-path,axis=1))) if ok and path.shape==ref.shape else -1
   cnt=int(raw[3]) if used else 0
   jump=None
   if ok:
    # cross-track difference between successive map-frame trajectories over their first shared 2 m
    if j in prev:
     tm,g,a=prev[j]
     if m['goal']==g and int(t)-tm<=250000000:
      u=np.argmin(np.linalg.norm(a-path[0],axis=1))
      s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(a,axis=0),axis=1))]
      h=np.r_[0,np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))]
      if s[-1]-s[u]>=2 and h[-1]>=2:
       b=np.array([np.interp(s[u]+2,s,z) for z in a.T])
       c=np.array([np.interp(2,h,z) for z in path.T])
       jump=float(np.linalg.norm(b-c))
    prev[j]=(int(t),m['goal'],path)
   else:prev.pop(j,None)
   rows.append(dict(t=t,group=j,goal=m['goal'],state=state,length=float(raw[1]),candidates=cnt,solver_ms=float(raw[4]) if used else 0,speed=speed,changed=int(status!=state),count_diff=cnt-refcnt,speed_diff=speed-v,path_diff=dif,length_diff=int(len(ref)!=len(path)),jump=jump))
 assert not list(solves)
 savecsv(k+'_planner.csv',rows)
 result={}
 for j in 'ABCD':
  r=[z for z in rows if z['group']==j]
  a=[z for z in r if z['state'] in ('ok','empty')]
  jumps=[z['jump'] for z in r if z['jump'] is not None]
  z=dict(status=dict(Counter(q['state'] for q in r)),n=len(r),candidate_total=sum(q['candidates'] for q in r),changed=sum(q['changed'] for q in r),candidate_changes=sum(q['count_diff']!=0 for q in r),speed_changes=sum(abs(q['speed_diff'])>1e-5 for q in r),path_changes=sum(q['length_diff'] or q['path_diff']>1e-4 for q in r),jump_n=len(jumps),jump95=round(float(np.percentile(jumps,95)),4) if jumps else None,solver95=round(float(np.percentile([q['solver_ms'] for q in a],95)),3) if a else None,path_length=round(float(np.mean([q['length'] for q in r])),3))
  result[j]=z
  print(k,j,z)
 (O/(k+'_planner.json')).write_text(json.dumps(result,indent=2))
for k in sys.argv[1:]:planner(k)
