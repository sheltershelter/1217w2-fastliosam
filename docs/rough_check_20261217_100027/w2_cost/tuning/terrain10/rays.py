from pathlib import Path
code=Path('terrain6/scan.py').read_text()
exec(code.split('for k,part')[0])
base=1797472827.2046
obs=[]
for part in sorted(p.glob('*.db3')):
 db=sqlite3.connect((p/part).as_uri()+'?mode=ro&immutable=1',uri=True)
 for d in db.execute("select data from messages where topic_id in (select id from topics where name='/rslidar_points_fairy') and timestamp between ? and ? order by id",(int((base+173)*1e9),int((base+207)*1e9))):
  exec(code[code.index('  msg='):code.index('  if not 174')].replace('  ',''))
  if not 174<ts-base<206:continue
  exec('if True:\n'+code[code.index('  assert msg'):code.index('  ids=')].replace('ds<9','ds<20'))
  origin=pos[bins]+mats[bins]@np.array([.1243,0,.3013333333])
  pts=np.c_[xx,yy,zz]
  ok=(pts[:,0]<origin[:,0])&(pts[:,2]<.1)&(pts[:,0]<5)
  pts=pts[ok];origin=origin[ok]
  # horizontal slices through the lower part of a potential obstacle
  for level in [-.36,-.29,-.24]:
   a0=(level-origin[:,2])/(pts[:,2]-origin[:,2])
   pp=origin+a0[:,None]*(pts-origin)
   ix,iy=np.floor((pp[:,:2]-[x,y])/r).astype(int).T
   hit=(a0>0)&(a0<1)&(abs(ix-610)<25)&(abs(iy-428)<13)
   keys=np.unique(iy[hit]*w+ix[hit])
   if len(keys):obs.append(np.c_[keys,np.full(len(keys),cnt),np.full(len(keys),level)])
  cnt+=1
print(cnt)
np.save('terrain10/rays.npy',np.vstack(obs))
