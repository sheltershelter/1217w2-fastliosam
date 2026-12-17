import json,numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
mpl.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'font.size':11})
ks=['1059','1118','140122','1608','141441','141201']
data=[json.load(open(k+'_strip.json')) for k in ks]
a=np.average([np.array([d['pct'][c] for c in ['any','ground','three','spread']]) for d in data[:3]],axis=0,weights=[d['n'] for d in data[:3]])
fig,(ax,bx)=plt.subplots(1,2,figsize=(12,5.2),gridspec_kw=dict(width_ratios=[1.27,1]))
fig.subplots_adjust(top=.77,bottom=.21,left=.075,right=.97,wspace=.24)
fig.text(.04,.91,'SCOUT MINI   |   远场回波能提供多少新信息？',size=19,weight='bold',color='#153451')
colors=['#387da5','#04a389','#ce852e','#883c68']
for j,(z,label) in enumerate(zip(a,['任意回波','分类地面','高度带内 ≥3 点','二维分散支持'])):
 x=np.arange(3)+.19*(j-1.5)
 ax.bar(x,z[2:],.18,color=colors[j],label=label)
 for pos,val in zip(x,z[2:]):
  ax.text(pos,val+.35,('%.2f'%val if val<1 else '%.1f'%val),fontsize=8,ha='center')
ax.set_xticks(range(3),['15–20 m','20–25 m','25–30 m'])
ax.set_ylabel('格帧占比 (%)')
ax.set_ylim(0,max(a[0,2:])*1.37)
ax.legend(ncol=2,loc='upper right',fontsize=9,frameon=False)
ax.set_title('三组建图包  /  车前 4 m 宽直带',loc='left',pad=15)
for i,k in enumerate(['1608','141441']):
 d=json.load(open(k+'_summary.json'))['path']
 vals=[d[v] for v in ['static_known_pct','any_pct','spread_pct','recent_spread_pct']]
 for j,v in enumerate(vals):
  y=4.8-i*5-j
  bx.barh(y,v,color=colors[j],height=.66)
  bx.text(v+1,y,('%.2f'%v)+'%',va='center',size=9)
bx.set_yticks([4.8-i*5-j for i in range(2) for j in range(4)],['静态已知','任意回波','二维支持','2 s 内支持']*2,fontsize=9)
for y,k in [(4.8,'1608'),(-.2,'141441')]:bx.text(112,y-1.4,k,ha='right',color='#153451',weight='bold')
bx.set_xlim(0,117);bx.set_xlabel('覆盖率 (%)')
bx.set_title('导航包  /  全局路径两侧各 2 m',loc='left',pad=15)
for axis in (ax,bx):
 axis.spines[['top','right','left']].set_visible(False)
 axis.tick_params(length=0,pad=6)
fig.text(.04,.04,'静态已知按 0.2 m 子格统计，实时支持按 1 m 格统计。二维支持是地形估计的候选条件，不能证明可通行。',color='#476177',size=10)
fig.savefig('coverage.png',dpi=160)
print(a)
