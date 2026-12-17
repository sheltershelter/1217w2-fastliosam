from pathlib import Path
import json
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
p=Path(__file__).resolve().parent
s=json.loads((p/'summary.json').read_text())['goals']
icp=json.loads((p/'scan_check.json').read_text())
plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,'text.color':'#192f46','axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False,'axes.spines.bottom':False,'xtick.color':'#415468','ytick.color':'#415468'})
fig,ax=plt.subplots(figsize=(10.2,4.5),dpi=130)
fig.subplots_adjust(left=.064,right=.982,top=.72,bottom=.14)
fig.text(.058,.89,'6 次起步都在定位偏移首次超过 5 cm 时中止',weight='bold',fontsize=18)
x=np.arange(6)
ax.set_axisbelow(True)
ax.yaxis.grid(visible=True,color='#e0e6ed',linewidth=.8)
for off,v,c,label in [(-.23,[r['abort_offset_cm'] for r in s],'#bd462c','中止时的定位偏移'),(0,[r['after_500ms_cm'] for r in s],'#3267a3','中止 0.5 秒后的定位偏移'),(.23,[r['deskew']['xy_cm'] for r in icp],'#148376','起转至中止的点云配准位移估计')]:
    b=ax.bar(x+off,v,width=.205,color=c,label=label)
    ax.bar_label(b,fmt='%.2f',padding=3,color=c,fontsize=10)
ax.axhline(5,ls='--',color='#a03421',lw=1.4)
ax.set_ylim(0,8.4);ax.set_yticks([0,2,4,5,6,8]);ax.tick_params(length=0,pad=6)
ax.set_xticks(x,[f"目标 {i+1}" for i in x]);ax.set_xlim(-.56,5.56)
ax.legend(ncol=3,frameon=False,loc='lower left',bbox_to_anchor=(0,1.02),borderaxespad=0,handlelength=1)
fig.text(.061,.023,'单位为厘米。虚线为转轴偏移上限。点云配准使用 IMU 姿态进行逐点旋转补偿，结果仅作交叉核对。',fontsize=10,color='#566b80')
fig.savefig(p/'pivot.png')
