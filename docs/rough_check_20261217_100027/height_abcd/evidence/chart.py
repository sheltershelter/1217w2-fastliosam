from evaluate import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'font.size':10,'axes.spines.top':False,'axes.spines.right':False})
M={j['case']:j for j in csv.DictReader((o/'metrics.csv').open())}
data=np.genfromtxt(o/'common_errors.csv',delimiter=',',names=True)
fig=plt.figure(figsize=(12,8.1),constrained_layout=True)
a1=fig.add_gridspec(2,2,height_ratios=[1.05,1])
ax=fig.add_subplot(a1[0,:]); bar=fig.add_subplot(a1[1,0]);sc=fig.add_subplot(a1[1,1])
fig.suptitle('颠簸路面  /  地图相对高程与 GNSS 的差异',fontsize=17,fontweight='bold')
colors=['#234b75','#008c83','#db672d','#9064b4','#b74676'];labels=['A  原离线图','B  刚体旋转','C  INS 初始化','D  三个静止窗口','D+  偏置诊断']
ts=data['seconds']
ax.axvspan(ts[split],ts[-1],color='#d6e9f5',alpha=.55)
ax.axhline(0,lw=.8,c='#798996')
for j,n in enumerate(['ref','B','C','D1','Dcheck']):
 if n not in M: continue
 if n=='D1' and 'D3' in M:
  d=np.stack([data[c] for c in ['D1','D2','D3']]); ax.fill_between(ts[1:],d.min(0)[1:],d.max(0)[1:],color=colors[j],alpha=.24)
  ax.plot(ts[1:],d.mean(0)[1:],label=labels[j],color=colors[j],lw=1.5,ls='--')
 else:ax.plot(ts[1:],data[n][1:],label=labels[j],lw=1.8,color=colors[j])
ax.set(xlim=(170,590),ylabel='相对高度差 (m)',xlabel='相对首帧雷达时间 (s)')
ax.grid(axis='y',alpha=.18);ax.text(.985,.91,'末段留出',transform=ax.transAxes,ha='right',color='#396386')
ax.legend(ncol=5,loc='lower center',bbox_to_anchor=(.5,1),frameon=False)
j=0
for n,c,lab in zip(['ref','B','C','D1','D2','D3','Dcheck'],[0,1,2,3,3,3,4],['A','B','C','D1','D2','D3','D+']):
 if n not in M:continue
 v=float(M[n]['rmse_m']); bar.barh(j,v,color=colors[c],height=.58);bar.text(v+.015,j,f'{v:.3f}',va='center')
 bar.text(-.04,j,lab,ha='right',va='center');j+=1
bar.set(yticks=[],xlim=(0,1.28),xlabel='各组自身关键帧，单位 m');bar.invert_yaxis()
bar.set_title('相对高程 RMSE  ·  保留首帧基准',loc='left');bar.grid(axis='x',alpha=.16)
for j,n in enumerate(['ref','B','C','D1','Dcheck']):
 if n not in M:continue
 x,y=[float(M[n][u])*100 for u in ['slope_x','slope_y']]
 sc.annotate('',(x,y),(0,0),arrowprops=dict(arrowstyle='->',color=colors[j],lw=2))
 sc.text(x+(.035 if j!=3 else -.07),y+(.025 if j!=3 else -.07),['A','B','C','D1','D+'][j],color=colors[j],ha='left' if j!=3 else 'right')
sc.set_aspect('equal',adjustable='box');sc.set(xlim=(-.63,1.65),ylim=(-.22,1.47),xlabel='沿 X 的差值坡度 (%)',ylabel='沿 Y 的差值坡度 (%)')
sc.set_title('误差平面坡度向量  ·  越接近原点越小',loc='left');sc.grid(alpha=.18)
fig.savefig(o/'results.png',dpi=155);fig.savefig(w/'preview.png',dpi=75)
