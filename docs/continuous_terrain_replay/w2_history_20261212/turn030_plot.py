"""Nominal geometry illustration for a 5 degree left turn. No vehicle interface."""
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon, Circle, Rectangle

plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                     'text.color':'#16283b','xtick.color':'#51667c','ytick.color':'#51667c'})
angle=math.radians(5)
rot=np.array([[math.cos(angle),-math.sin(angle)],[math.sin(angle),math.cos(angle)]])
pt=np.array([.31,.31])
assert np.all(np.abs(rot.T@pt) < [.348,.290]) and np.linalg.norm(pt)>.30
fig,axes=plt.subplots(1,2,figsize=(10.5,6.2))
fig.subplots_adjust(top=.78,bottom=.13,left=.065,right=.98,wspace=.19)
fig.text(.5,.93,'半径 0.30 m 能否覆盖车角？',weight='bold',size=18,ha='center')
fig.text(.5,.87,'名义车身 0.696 × 0.580 m　｜　左转 5°　｜　红点为示例障碍 (0.31, 0.31) m',size=11,ha='center')
for i,ax in enumerate(axes):
    ax.set_aspect('equal')
    ax.set_xlim(-.64,.64)
    ax.set_ylim(-.64,.64)
    ax.set_xticks(np.arange(-2,3)*.3)
    ax.set_yticks(np.arange(-2,3)*.3)
    ax.set_axisbelow(True)
    ax.grid(color='#d4dee8',lw=.8)
    for spine in ax.spines.values(): spine.set_visible(False)
    ax.add_patch(Rectangle((.3,.3),.3,.3,facecolor='#ffe8cf',edgecolor='#d77f34'))
    ax.text(.45,.51,'左前未知格',ha='center',fontsize=10,color='#924311')
    ax.set_title(['中心单圆会漏检','四个圆覆盖车身'][i],weight='bold',fontsize=13,pad=11)
    corners=np.array([[-.348,-.29],[.348,-.29],[.348,.29],[-.348,.29]]) @ rot.T
    for c in corners/2 if i else [[0,0]]:
        ax.add_patch(Circle(c,.30,fc='#18899c14',ec='#168196',lw=1.7))
        ax.plot(*c,'.',c='#168196',ms=7)
    ax.add_patch(Polygon(corners,closed=True,fill=False,edgecolor='#17344d',lw=2.3))
    ax.annotate('车头',xy=rot@[.32,0],xytext=rot@[.068,0],va='center',arrowprops={'arrowstyle':'->','color':'#17344d','lw':1.5})
    ax.plot(*pt,'o',ms=8,color='#ce322b',mec='white',zorder=5)
    ax.set_xlabel('前向 x / m')
axes[0].set_ylabel('左向 y / m')
fig.text(.5,.018,'示例用于说明几何覆盖，未计入附件、滑移及跟踪误差。',ha='center',size=10,color='#52657a')
fig.savefig(Path(__file__).with_name('turn030.png'),dpi=155)
