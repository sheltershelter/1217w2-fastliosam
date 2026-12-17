from base import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Patch
from matplotlib.ticker import FuncFormatter
fp=font_manager.FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams.update({'font.family':fp.get_name(),'axes.unicode_minus':False,'text.color':'#182F48','axes.labelcolor':'#182F48','xtick.color':'#47596B','ytick.color':'#47596B','font.size':11})
f,ax=plt.subplots(figsize=(12,5.7));f.subplots_adjust(left=.12,right=.975,top=.77,bottom=.16)
f.text(.045,.923,'W2 实车录包    |    10 个目标的控制状态',fontsize=18,fontweight='bold')
colors={'行驶跟踪':'#148580','原地对准':'#3F67BE','未放行或制动':'#E27C51','到达后等待':'#DDE5EB'}
ax.legend(handles=[Patch(facecolor=c,label=l)for l,c in colors.items()],ncol=4,frameon=False,loc='lower left',bbox_to_anchor=(-.10,1.006),borderaxespad=0)
for i,t,end,g in groups():
 s=subset(met,t,end)
 typ=lambda m:'到达后等待' if m['state']=='REACHED' else '未放行或制动' if m['state']!='TRACKING' else '原地对准' if m['start_alignment'] else '行驶跟踪'
 for k,rows in itertools.groupby(s,key=lambda m:typ(m[1])):
  a=list(rows);x=a[0][0]-t
  ax.barh(i,a[-1][0]-t+.05-x,left=x,color=colors[k],height=.62,zorder=2)
 label={1:'全局撤路',2:'中心圆全未知',8:'仅发出 1 次许可',9:'对准中断'}.get(i,'到达')
 ax.text(end-t+1,i,label,va='center',fontsize=10,color='#983714' if label!='到达' else '#526777')
ax.set_yticks(range(1,11),['目标 '+str(i)for i in range(1,11)])
ax.set_xlim(0,126);ax.set_ylim(10.65,.35);ax.set_xlabel('距本次下发目标的时间（秒）',labelpad=7)
ax.grid(axis='x',color='#E3EBF1');ax.spines[:].set_visible(False);ax.tick_params(length=0,pad=5)
f.text(.045,.023,'各行独立计时，按跟踪器状态着色。目标 8 仅有一次规划许可，未产生非零旋转指令。',fontsize=10,color='#526777')
f.savefig(Path(__file__).parent/'timeline.png',dpi=135)
