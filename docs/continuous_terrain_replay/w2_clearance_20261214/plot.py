"""Summarize W2 footprint and wall-test outputs."""
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle,Circle
root=Path(__file__).resolve().parent
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'font.size':11,'text.color':'#17304a','axes.titlecolor':'#17304a'})
fig=plt.figure(figsize=(12,5.5))
fig.text(.04,.917,'W2 直通道   /   每一层检查占了多宽？',fontsize=18,weight='bold')
fig.text(.04,.847,'通道宽度按膨胀前两侧硬格内边缘计，单位为米。右图按前方平行长墙、车身居中、直行超过 1 m 计算。',fontsize=10.7)
ax=fig.add_axes([.035,.16,.31,.59])
ax.add_patch(Rectangle((-.348,-.29),.696,.58,facecolor='#dbe9f4',edgecolor='#163b5b',lw=1.8))
for x in [-.12,0,.325]:
    ax.add_patch(Circle((x,0),.30,facecolor='#079c90',alpha=.12))
    ax.add_patch(Circle((x,0),.30,edgecolor='#068878',lw=1.6,fill=False))
    ax.plot(x,0,'o',color='#068878',ms=4)
ax.annotate('车头',xy=(.615,0),xytext=(.42,-.02),arrowprops=dict(arrowstyle='->',color='#163b5b'),fontsize=10)
ax.plot([-.348]*2,[.29,-.29],'o',color='#c54836',ms=6)
ax.annotate('后角超出圆约 6.9 cm',xy=(-.348,.29),xytext=(-.29,.45),color='#ad351e',fontsize=11,arrowprops=dict(arrowstyle='->',color='#ad351e'))
ax.set(xlim=(-.5,.69),ylim=(-.42,.55),aspect='equal')
ax.axis('off')
fig.text(.046,.167,'名义外廓 0.696 × 0.580 m',size=11,weight='bold')
fig.text(.046,.109,'三圆半径 0.30 m，圆心偏置 −0.12 / 0 / +0.325 m',size=9.5)
ax=fig.add_axes([.478,.218,.494,.518])
items=[('名义车宽',.58),('仅三圆',.60),('加两侧膨胀',1.20),('前方常规检查',1.56),('慢弯附加扫掠',1.92)]
walls=np.genfromtxt(root/'walls.csv',delimiter=',',names=True)
center=walls[(walls['pad_cells']==1)&(walls['shift_cm']==0)]
for j,(tag,w) in enumerate(items):
    y=4-j
    ax.barh(y,w,color=['#a2b4c3','#568398','#32899e','#087e74','#1555aa'][j],height=.49,zorder=2)
    ax.text(-.06,y,tag,ha='right',va='center',size=11)
    ax.text(w-.042,y,f'{w:.2f}',color='white',ha='right',va='center',weight='bold')
    if j>=3:
        key='regular' if j==3 else 'slow_sweep'
        limit=min(center['gap_cells'][center[key]==1])*.3
        ax.plot(limit,y,'D',color='#ba4c26',ms=6)
        ax.text(limit+.045,y,f'{limit:.2f}',color='#a84424',va='center',weight='bold')
ax.set(xlim=(0,2.4),ylim=(-.55,4.55),yticks=[],xticks=np.arange(0,2.41,.30))
ax.grid(axis='x',color='#dae3e8')
for sp in ax.spines.values():sp.set_visible(False)
ax.tick_params(colors='#51657a',length=0,pad=5)
fig.text(.478,.105,'色条为几何宽度，红色菱形为 0.30 m 栅格测试中首个通过的宽度。',fontsize=10)
fig.savefig(root/'clearance.png',dpi=130)
