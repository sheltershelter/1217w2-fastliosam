from cells import *
out=Path(__file__).resolve().parent/tag
g=next(messages('/grid_cost_map/global_grid_map',GridMap))
r=g.info.resolution
length=np.array([g.info.length_x,g.info.length_y])
orig=np.array([g.info.pose.position.x,g.info.pose.position.y])-length/2
def layers(m,shape,names):
 assert m.outer_start_index==m.inner_start_index==0
 return np.stack([np.array(m.data[m.layers.index(name)].data).reshape(shape)[::-1,::-1] for name in names])
base=layers(g,np.rint(length[::-1]/r).astype(int),['terrain_observation_count','traversability'])
def prior(t,xy):
 coords=world(t,xy+np.array([[0,0],[-1,-1],[-1,1],[1,-1],[1,1]])*.1497)
 x,y=np.floor((coords-orig)/r).astype(int).T
 n,c=base[:,y,x]
 good=((n>=1)|(c<1))&np.isfinite(c)
 return int(sum(good)),round(float(c[good].max()),4) if good[0] and sum(good)>=3 else None
focus={"151545":[4848,4948,5048,4849,4949,5049],"151323":[4948,5048],"150218":[5051,5151,5050,5150]}[tag]
start={'150218':1797318221,'151323':1797318848,'151545':1797318945}[tag]
occ={ns(m):m for _,m in d['/grid_cost_map/local_occupancy_grid_map']}
rows=[];hard=[]
for m in messages('/grid_cost_map/local_grid_map',GridMap):
 t=ns(m)
 if t not in tf or t not in occ or t/1e9<start:continue
 a=layers(m,(100,100),['terrain_observation_count','elevation','traversability'])
 for k in focus:
  j,i=divmod(k,100)
  xy=np.array([i-49.5,j-49.5])*.3
  n,c=prior(t,xy)
  rows.append([fmt(t/1e9),*np.round(xy,2),*np.round(world(t,xy),3),n,c,*np.round(a[:,j,i],3),occ[t].data[k]])
 for j,i in np.argwhere((a[0]>0)&np.isfinite(a[1])&(a[2]>=.99)):
  xy=np.array([i-49.5,j-49.5])*.3
  if np.linalg.norm(xy)>1.6:continue
  key=np.floor(world(t,xy)/.30).astype(int)
  hard.append([fmt(t/1e9),*np.round(xy,2),*key,*np.round(a[:,j,i],3)])
with (out/'priors.csv').open('w') as f:
 w=csv.writer(f);w.writerow('stamp x y wx wy supports prior count elevation cost occupied'.split());w.writerows(rows)
with (out/'hard.csv').open('w') as f:
 w=csv.writer(f);w.writerow('stamp x y key_x key_y count elevation cost'.split());w.writerows(hard)
print(tag,len(rows),len(hard))
for xy in sorted(set(tuple(a[1:3]) for a in rows)):
 sel=[a for a in rows if tuple(a[1:3])==xy and a[-1]==-1]
 if sel:print(xy,len(sel),sel[0],sel[-1][0],Counter((x[6],x[7]) for x in sel).most_common(6))
