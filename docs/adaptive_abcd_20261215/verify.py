from measure import *
s=[]
for k,j in [('trace','A'),('trace','B'),('trace','C'),('guard','C')]:
 matches=[line for line in open(H/k/(j+'.csv.trace')) if line.startswith('V ') or (' 50 18 ' in line or ' 51 19 ' in line) and line.split()[2:4] in (['50','18'],['51','19'])]
 s.append(k+' '+j+' '+str(len(matches))+'\n'+''.join(matches))
(O/'memory_trace.txt').write_text(''.join(s))
a=open(H/'1608/solve.out').readlines()[::4];b=open(H/'guard/solve.out').readlines()
assert len(a)==len(b)==531
def clean(line):
 v=line.split()
 return v[2:4]+v[5:]
diff=sum(clean(x)!=clean(y) for x,y in zip(a,b))
print('guard changed',diff)
(O/'guard_check.json').write_text(json.dumps(dict(frames=len(a),changed_excluding_reference_length_and_timing=diff)))
for k in ['1608','141441','curves','guard','repeat']:
 d=json.load(open(O/(k+'_maps.json')))
 assert all(not z['core_loss'] and not z['core_gain'] and not z['inner'] for z in d.values())
 if k in ('1608','141441','curves'):
  z=json.load(open(O/(k+'_planner.json')))
  print(k,[v['status'] for v in z.values()])
def arc(line):
 p=np.array(line.split()[7:],float).reshape(-1,2)
 u=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
 return np.stack([np.interp(np.linspace(0,u[-1],201),u,v) for v in p.T],axis=1)
curves=open(H/'curves/solve.out').readlines()
for j in range(1,4):
 print('resampled',j,max(np.max(np.linalg.norm(arc(x)-arc(y),axis=1)) for x,y in zip(curves[::4],curves[j::4]) if ' ok ' in x and ' ok ' in y))
samples=[]
for i,(x,y,z) in enumerate(zip(curves[::4],curves[2::4],curves[3::4])):
 if ' ok ' in x and len(x.split())!=len(y.split()):
  samples.append(dict(index=i,A_pts=(len(x.split())-7)//2,C_pts=(len(y.split())-7)//2,D_pts=(len(z.split())-7)//2,arc_max_m=float(np.max(np.linalg.norm(arc(x)-arc(y),axis=1)))))
savecsv('curve_sampling.csv',samples)
