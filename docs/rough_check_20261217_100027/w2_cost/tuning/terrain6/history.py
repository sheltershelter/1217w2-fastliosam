import numpy as np
def read(file,key='grid'):return np.load(file+'.npz')[key]
masks=[read(s,k) for s,k in [('terrain2/final','weak'),('terrain3/final','release'),('terrain4/piece','soft'),('terrain5/E_review','release')]]
print('source decisions',[z.sum() for z in masks], 'overlap',(np.sum(masks,axis=0)>1).sum())
grids=[read(z) for z in ['../B/processed_map','weighted/verified','terrain2/verified','terrain3/verified','terrain4/verified','terrain5/E_review_verified','terrain6/trial_verified']]
for l,(before,after) in enumerate(zip(grids,grids[1:]),1):
 print(l,'hard_to_soft',((before>=99)&(after>=0)&(after<99)).sum(),'soft_lower',((before>=0)&(before<99)&(after>=0)&(after<before)).sum(),'soft_to_hard',((before>=0)&(before<99)&(after>=99)).sum(),'known_to_unknown',((before>=0)&(after<0)).sum(),'unknown_to_known',((before<0)&(after>=0)).sum())
