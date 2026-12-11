"""Visualize the frozen-scene control and paired observed W2 label rates."""
import json
from pathlib import Path
import sys
import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
import numpy as np

OUT=Path(__file__).resolve().parent
RUNS=('1059','1110','1118')


def render(trial):
    frozen=[json.loads((trial/'frozen'/run/'frozen.json').read_text()) for run in RUNS]
    (OUT/'frozen_scene_control.json').write_text(json.dumps(frozen,ensure_ascii=False,indent=2)+'\n')
    observed=json.loads((OUT/'observed_label_rates.json').read_text())
    fontfile='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(fontfile)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=fontfile).get_name(),
                         'axes.spines.top':False,'axes.unicode_minus':False})
    fig,axes=plt.subplots(2,2,figsize=(10.8,7.5),layout='constrained')
    fig.suptitle('颠簸与 W2 动态滤除',fontsize=16)
    cols=('#365d8a','#bd6640')
    x=np.arange(3)
    for i,(key,title) in enumerate((('nonground_dynamic_p95_pct','固定结构点被判动态'),('ground_removed_p95_pct','地面点被连带剔除'))):
        p=axes[0,i]
        y=[next(x for x in d['results'] if x['phase']=='tilt')[key] for d in frozen]
        bars=p.bar(x,y,width=.52,color=cols[1],label='加入实测横滚和俯仰')
        p.bar_label(bars,fmt='%.2f',padding=3)
        p.axhline(0,color=cols[0],label='姿态不变：三组均为 0')
        p.set(xticks=x,xticklabels=RUNS,ylabel='帧级剔除比例 P95（%）',title='冻结场景 · '+title,
              ylim=(0,max(y)*1.24))
        p.legend(frameon=False,fontsize=8)
        p.grid(axis='y',alpha=.22)
    for i,(key,title) in enumerate((('repeat_nonground','疑似固定结构点的动态标签'),('ground_all','预处理地面点被剔除'))):
        ax=axes[1,i]
        rows=[r['profiles']['0.3']['group_rows'] for r in observed['runs']]
        delta=[100*np.array([q[1][key]-q[0][key] for q in v]) for v in rows]
        ax.boxplot(delta,positions=x,widths=.47,patch_artist=True,showfliers=True,
                   boxprops={'facecolor':'#bfd2dc','edgecolor':'#365d8a'},
                   medianprops={'color':'#bd6640','linewidth':1.8})
        ax.axhline(0,color='#777777',lw=1,ls=':')
        for j,values in enumerate(delta):
            ax.text(j+.24,np.median(values),f'{np.median(values):+.1f}',fontsize=8,va='center')
        ax.set(title='实车配对 · '+title,ylabel='强振动 − 弱振动（百分点）',xticks=x,xticklabels=RUNS)
        ax.grid(axis='y',alpha=.22)
    fig.savefig(OUT/'w2_rough_dynamics.png',dpi=160)
    plt.close(fig)


if __name__=='__main__':
    render(Path(sys.argv[1]))
