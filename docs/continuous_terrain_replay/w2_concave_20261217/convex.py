from pathlib import Path
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from compare import inputs,sample
from matplotlib.ticker import PercentFormatter
mpl.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':12,'axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False,'axes.spines.bottom':False,'text.color':'#172f44','xtick.color':'#465e71','ytick.color':'#465e71','xtick.major.size':0,'ytick.major.size':0})
fig=plt.figure(figsize=(11,8.5))
a=fig.add_axes([.095,.365,.865,.465])
b=fig.add_axes([.095,.116,.865,.155])
r=np.linspace(0,1,1001)
teal='#007c69'
fig.text(.092,.937,'递减凸函数  /  低风险段减速更快',fontsize=22,weight='bold')
fig.text(.094,.894,'SCOUT MINI   /   W2      ·      纵向地形限速（m/s）      ·      巡航 0.80，最高软代价处 0.12',color='#486176')
for ax in [a,b]:
    ax.set_xlim(0,1)
    ax.set_xticks(np.arange(11)/10)
    ax.grid(axis='y',color='#e3e9ee')
    ax.set_axisbelow(True)
    ax.tick_params(pad=7)
a.set_ylim(.095,.83)
a.set_yticks(np.arange(1,9)/10)
a.tick_params(labelbottom=False)
for c,col,ls,lw,label in [(0,'#384e68','--',2.2,'原线性   λ = 0'),(-.25,teal,'-',3.8,'轻度凸   λ = −0.25'),(-.5,'#5376cc','-',2,'中度凸   λ = −0.50'),(.25,'#d47c29','-',2,'上版轻度凹   λ = +0.25')]:
    a.plot(r,.8-.68*(r-c*r*(1-r)),ls,color=col,lw=lw,label=label,zorder=4 if c==.25 else 2)
a.legend(loc='lower left',frameon=True,edgecolor='white',framealpha=.95,fontsize=12,handlelength=2.8,labelspacing=.55)
a.plot([.5,.5],[.46,.4175],color=teal,lw=2)
a.scatter([.5,.5],[.46,.4175],color=['#384e68',teal],edgecolor='white',s=74,zorder=6)
a.annotate('风险 0.50 时，较线性降幅最大\n0.4600 → 0.4175 m/s',(.5,.438),(.67,.69),color=teal,weight='bold',fontsize=12,va='center',arrowprops=dict(arrowstyle='-',color=teal,lw=1,connectionstyle='angle,angleA=180,angleB=45,rad=6'),bbox=dict(boxstyle='round,pad=.5',fc='#eaf7f3',ec='none'))
groups = {name:sample(f,m)[1] for name,f,m in inputs}
risk = np.concatenate(list(groups.values()))
for label,values in [*groups.items(), ('total',risk)]:
    print(label,len(values),'mean caps (previous concave, linear, mild convex, medium convex)',
          [round(float((.8-.68*(values-c*values*(1-values))).mean()),6) for c in (.25,0,-.25,-.5)])
print("median risk, fraction below 0.3",np.median(risk),np.mean(risk<.3))
fig.text(.094,.296,'12 月 17 日三份录包合并  ·  各风险区间的采样点占比',weight='bold',fontsize=14)
fig.text(.96,.296,f'{len(risk):,} 个有效点   /   中位风险 {np.median(risk):.3f}',ha='right',color=teal)
b.hist(risk,bins=np.linspace(0,1,41),weights=np.ones(len(risk))/len(risk),color='#5eaaa0',rwidth=.86)
b.yaxis.set_major_formatter(PercentFormatter(1,decimals=0))
b.set_xlabel('归一化地形风险  r',labelpad=6)
fig.text(.094,.013,'按离线全局地图每 0.10 m 采样，剔除三圆触及硬格或全未知的点。曲线仅表示地形基础限速，实际车速还受其他约束。',fontsize=10,color='#536a7e')
fig.savefig(Path(__file__).with_name('convex.png'),dpi=180)
