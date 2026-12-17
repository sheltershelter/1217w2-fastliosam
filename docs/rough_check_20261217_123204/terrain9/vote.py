from pathlib import Path
code=Path('terrain9/edge.py').read_text()
guard="""
# Preserve inflation near repeated raw high returns, including rear observations.
obs=np.zeros(a.size,dtype=np.int32)
hits=np.zeros(a.size,dtype=np.int32)
for fp in Path('terrain6').glob('near*.npy'):
 ids,d,mn,med,mx,hi,n,vx,vy,ts=np.load(fp,mmap_mode='r')
 key=ids.astype(int)
 ok=(ts%5!=2)&(n>=2)&(hi>=l['floor'].ravel()[key]+.16)
 np.add.at(obs,key[(ts%5!=2)&(n>=2)],1)
 np.add.at(hits,key[ok],1)
removed &= ~nd.binary_dilation((hits>=np.maximum(3,(obs+3)//4)).reshape(a.shape)&~src)
"""
exec(code.replace('hard=orig&~removed',guard+'\nhard=orig&~removed').replace('terrain9/edge.npz','terrain9/vote.npz'))
