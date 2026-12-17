exec(open('terrain4/model.py').read().split("print('variant")[0])
p=load('terrain4/planes');e=load('terrain4/main');d=load('terrain4/audit')
q=np.unique(j[steep]*w+i[steep])
cells=np.flatnonzero(seed&expand(np.isin(np.arange(a.size).reshape(a.shape),q)))
print('x y up down up2 down2 RMS rough n flat audit flags: old main audit dense hold')
for u in cells:
 print(round(x+(u%w+.5)*r,1),round(y+(u//w+.5)*r,1),*[round(100*p[k].flat[u]) if np.isfinite(p[k].flat[u]) else '-' for k in ['up','down','up2','down2','rmse','rough']],*[int(z.flat[u]) for z in [e['n'],e['flat'],d['flat'],orig,veto(e),veto(d),dense,hold]])
