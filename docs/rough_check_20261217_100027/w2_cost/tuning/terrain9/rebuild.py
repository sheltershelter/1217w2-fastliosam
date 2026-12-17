from pathlib import Path
prefix=Path('terrain7/build.py').read_text().split('np.savez_compressed')[0]
gate="""
# Test transient rear returns followed by repeated low-spread observations
flat=train&(n>=3)&(mx-mn<.09)
level,=quantiles(flat,[.25])
high=rear&(mx-level[k]>=.15)
last=np.full(N,-1.)
np.maximum.at(last,k[train&high],t0[train&high])
late=flat&(t0>last[k])&(abs(med-level[k])<.06)
robust=(cnt(late)>=5)&(cnt(train&~rear&(n>=2)&(hi-level[k]>=.15))==0)&(cnt(train&high)>=1)
exclude=exclude|(high&robust[k])
"""
exec(prefix.replace('use=train&~exclude',gate+'\nuse=train&~exclude'))
orig=np.load('terrain7/layers.npz')
g=cost.astype('i1');g[distance<.20001]=100
dst=nd.distance_transform_edt((g>=0)&(g<99))*r
print('start',g[j[0],i[0]],dst[j[0],i[0]],'angle',layer(slope)[j[0],i[0]],'45',dst[j[2250],i[2250]])
lost=orig['hard']&~hard
print('lost gained auditLoss',lost.sum(),(hard&~orig['hard']).sum(),(lost&(orig['audit_pos']|orig['audit_neg'])).sum())
print('start window',g[423:434,600:611])
np.savez_compressed('terrain9/rebuild.npz',grid=g,hard=hard,xy=m['xy'],res=r,frame=m['frame'])
