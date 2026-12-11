#!/usr/bin/env python3
"""Plot actual simulated vehicle trajectories and their map references."""
import gzip
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
from matplotlib.ticker import MaxNLocator
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
INK, MUTED, BLUE, ORANGE, TEAL = '#172b39', '#49616e', '#006fbe', '#c55531', '#007467'
GREY, PAPER = '#6d7885', '#ffffff'


def read(path):
    with gzip.open(path, 'rt') as stream:
        run = json.load(stream)
    trace = run['trace']
    run['xy'] = np.array([row['pose'][:2] for row in trace])
    run['distance'] = np.linalg.norm(np.diff(run['xy'], axis=0), axis=1).sum()
    run['duration'] = trace[-1]['t_s']
    run['gap'] = min(row['bollard_gap_m'] for row in trace)
    return run


def font():
    for style in ('Regular','Bold'):
        path = Path(f'/tmp/scout-b-route-NotoSC-{style}.otf')
        if not path.is_file():
            from fontTools.ttLib import TTFont
            with TTFont(f'/usr/share/fonts/opentype/noto/NotoSansCJK-{style}.ttc',fontNumber=2) as font_file:
                font_file.save(path)
        font_manager.fontManager.addfont(str(path))
    plt.rcParams.update({'font.family':'Noto Sans CJK SC','axes.unicode_minus':False,
                         'axes.labelcolor':MUTED,'xtick.color':MUTED,'ytick.color':MUTED,
                         'xtick.labelsize':9,'ytick.labelsize':9,'figure.facecolor':PAPER})


def background(path):
    points = np.loadtxt(path,skiprows=11,usecols=(0,1))
    low, high = np.floor(points.min(axis=0)), np.ceil(points.max(axis=0))
    x,y = [np.arange(x0,x1+.12,.12) for x0,x1 in zip(low,high)]
    count, _, _ = np.histogram2d(*points.T,bins=(x,y))
    return np.ma.masked_equal(np.log1p(count.T),0), [x[0],x[-1],y[0],y[-1]]


def setup(ax, pcd_layer, xlim, ylim):
    shade = LinearSegmentedColormap.from_list('points',['#eef2f5','#a7b6bf','#647984'])
    ax.set_facecolor('#f8fafb')
    img, extent = pcd_layer
    ax.imshow(img,origin='lower',extent=extent,cmap=shade,vmin=.3,vmax=2.6,interpolation='nearest',zorder=0)
    ax.set(xlim=xlim,ylim=ylim,aspect='equal',xlabel='地图 X（m）',ylabel='地图 Y（m）')
    ax.xaxis.set_major_locator(MaxNLocator(nbins=6))
    ax.yaxis.set_major_locator(MaxNLocator(nbins=6))
    ax.grid(color='#7c95a7',alpha=.19,linewidth=.55)
    ax.tick_params(length=3)
    for spine in ax.spines.values():
        spine.set_color('#aab9c3')
        spine.set_linewidth(.7)


def guide(ax, points, *, color=GREY, ls=(0,(4,3))):
    ax.plot(*np.array(points).T[:2],ls=ls,color=color,lw=1.7,zorder=3)


def trace(ax, run, color=BLUE, success=True, arrows=()):
    xy=run['xy']
    ax.plot(*xy.T,color=PAPER,lw=4.7,zorder=4)
    ax.plot(*xy.T,color=color,lw=2.75 if success else 1.8,ls='-' if success else (0,(5,3)),zorder=5,
            solid_capstyle='round')
    ax.scatter(*xy[0],s=62,marker='o',fc=TEAL,ec=PAPER,lw=1.25,zorder=10)
    ax.scatter(*xy[-1],s=65,marker='s' if success else 'X',fc=color,ec=PAPER,lw=1.2,zorder=11)
    if success:
        ax.scatter(*run['goal'],s=128,marker='*',fc='#ffd46f',ec=INK,lw=.75,zorder=10)
    for t in arrows:
        a,b = np.searchsorted([r['t_s'] for r in run['trace']], [t-.22,t+.22])
        if b<len(xy) and np.linalg.norm(xy[b]-xy[a])>.1:
            ax.annotate('',xy=xy[b],xytext=xy[a],arrowprops=dict(arrowstyle='-|>',color=color,
                        lw=1.5,mutation_scale=11,shrinkA=0,shrinkB=0),zorder=7)


def mark(ax, label, xy, offset):
    ax.annotate(label,xy=xy,xytext=offset,textcoords='offset points',fontsize=10,color=INK,weight='bold',
                bbox=dict(fc=PAPER,ec='#adbec9',boxstyle='round,pad=.22',lw=.6,alpha=.95),
                arrowprops=dict(arrowstyle='-',color=MUTED,lw=.8),zorder=14)


def title(ax,name):
    ax.set_title(name,loc='left',fontsize=15,color=INK,weight='bold',pad=8)


def main():
    t2=read(HERE/'turn2_recorded/trace.json.gz')
    t4=read(HERE/'turn4_replanned_recorded/trace.json.gz')
    failed_alignment=read(HERE/'turn4_recorded/trace.json.gz')
    failed_bollard=read(HERE/'turn4_aligned/trace.json.gz')
    assert all(run['status']=='reached_and_settled' for run in (t2,t4))
    with gzip.open(HERE.parent/'fit/profile_b-2.0/bollard_early-fixed.json.gz','rt') as stream:
        stone=np.array(json.load(stream)['geometry']['scoring_points'])
    replan=json.loads((HERE/'turn4_replanned_recorded/replanned_reference.json').read_text())
    lower, upper=np.array(replan['marked_bollard_bounds'])
    layer=background(t2['pcd'])
    font()
    fig=plt.figure(figsize=(14.6,11.3))
    fig.subplots_adjust(left=.064,right=.97,top=.846,bottom=.178)
    gs=fig.add_gridspec(2,2,width_ratios=[1.31,1],hspace=.37,wspace=.20)
    overview=fig.add_subplot(gs[:,0])
    initial=fig.add_subplot(gs[0,1])
    obstacle=fig.add_subplot(gs[1,1])

    setup(overview,layer,(-25,25),(-34.5,12))
    title(overview,'两条全程路线')
    for run in (t2,t4):
        guide(overview,run['original_reference'])
    guide(overview,t4['driven_reference'],color=TEAL,ls=(0,(1.6,2.2)))
    trace(overview,t2,arrows=(3.6,12.0,15.8))
    trace(overview,t4,arrows=(15.0,26.0,40.0,52.0,62.0))
    overview.scatter(*stone.mean(axis=0),s=49,color=ORANGE,ec=PAPER,lw=.9,zorder=9)
    mark(overview,'目标 2',t2['goal'],(9,18))
    mark(overview,'目标 4',t4['goal'],(-63,-12))
    mark(overview,'目标 4 起点',t4['xy'][0],(-43,22))
    mark(overview,'目标 2 起点',t2['xy'][0],(-87,-16))
    mark(overview,'石墩',stone.mean(axis=0),(-45,21))

    setup(initial,layer,(-34,-10),(-4.5,13.5))
    title(initial,'目标 4 · 起步对照')
    guide(initial,t4['original_reference'])
    guide(initial,t4['driven_reference'],color=TEAL,ls=(0,(1.6,2.2)))
    trace(initial,failed_alignment,color=ORANGE,success=False)
    trace(initial,t4,arrows=(3,8,12))
    mark(initial,'原路线起步后偏离并停住',failed_alignment['xy'][-1],(13,7))
    mark(initial,'重规划后接回通行方向',(-17.26,-1.31),(16,-1))

    setup(obstacle,layer,(7.0,18.7),(-6.0,3.7))
    title(obstacle,'目标 4 · 石墩对照')
    guide(obstacle,t4['original_reference'])
    guide(obstacle,t4['driven_reference'],color=TEAL,ls=(0,(1.6,2.2)))
    obstacle.add_patch(Rectangle(lower,*(upper-lower),fc='#facaab',ec=ORANGE,lw=.8,alpha=.52,zorder=2))
    obstacle.scatter(*stone.T,color=ORANGE,s=7,lw=0,alpha=.65,zorder=6,rasterized=True)
    trace(obstacle,failed_bollard,color=ORANGE,success=False)
    trace(obstacle,t4,arrows=(38,43))
    mark(obstacle,'原路线进入石墩占地',failed_bollard['xy'][-1],(-73,40))
    mark(obstacle,'石墩回波',stone.mean(axis=0),(21,9))

    fig.text(.067,.951,'清单 B · 实录地图全程闭环路线',color=INK,fontsize=25,weight='bold')
    fig.text(.068,.911,'11 月 26 日点云地图  /  期望车速 2.0 m/s  /  两条蓝线使用录包起步姿态',
             color=MUTED,fontsize=12)
    fig.add_artist(Line2D([.067,.97],[.889,.889],transform=fig.transFigure,color='#9cb2bf',lw=.8))
    legend=[
        Line2D([],[],color=BLUE,lw=3,label='到达目标的仿真轨迹'),
        Line2D([],[],color=GREY,ls=(0,(4,3)),lw=1.7,label='录包原参考路线'),
        Line2D([],[],color=TEAL,ls=(0,(1.6,2.2)),lw=1.7,label='目标 4 重规划参考线'),
        Line2D([],[],color=ORANGE,ls=(0,(5,3)),lw=1.9,label='目标 4 原路线失败轨迹'),
        Line2D([],[],marker='o',ls='',mfc=TEAL,mec=PAPER,ms=9,label='回放起点'),
        Line2D([],[],marker='s',ls='',mfc=BLUE,mec=PAPER,ms=8,label='到达后停止位置'),
        Line2D([],[],marker='*',ls='',mfc='#ffd46f',mec=INK,ms=11,label='任务目标'),
        Line2D([],[],marker='o',ls='',mfc=ORANGE,mec=ORANGE,ms=5,label='石墩回波'),
    ]
    fig.legend(handles=legend,loc='lower left',bbox_to_anchor=(.064,.099),ncol=4,frameon=False,
               handletextpad=.5,columnspacing=1.5,labelspacing=.78,labelcolor=INK,fontsize=10)
    fig.text(.069,.065,
             f'目标 2 行驶 {t2["distance"]:.1f} m，用时 {t2["duration"]:.2f} s。'
             f'目标 4 在出发前把石墩标入全局地图，重规划后行驶 {t4["distance"]:.1f} m，用时 {t4["duration"]:.2f} s。',
             color=MUTED,fontsize=10.2)
    fig.text(.069,.041,'局部点云按虚拟车位姿实时生成。到达由跟踪控制器判定，图中保留停车点与任务目标的距离。',
             color=MUTED,fontsize=10.2)
    dest=HERE/'清单B_实录地图全程闭环路线.png'
    fig.savefig(dest,dpi=200)
    print(dest)


if __name__ == '__main__':
    main()
