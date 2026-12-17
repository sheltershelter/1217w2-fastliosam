from data import *
import matplotlib.pyplot as plt
fig,ax=plt.subplots(figsize=(12,7))
q=(X>-5)&(X<127)&(Y>-4)&(Y<70)
ax.scatter(X[q],Y[q],s=.02,c=Z[q],cmap='viridis',vmin=-.4,vmax=3)
ax.plot(*path[:,:2].T,color='red',lw=1);ax.set_xticks(np.arange(0,130,5));ax.set_yticks(np.arange(0,71,5));ax.set_aspect('equal');ax.grid(alpha=.3);fig.tight_layout();fig.savefig('terrain6/controls.png',dpi=90)
