from data import *
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap,BoundaryNorm
from matplotlib.patches import Patch,Circle,Rectangle
from matplotlib.lines import Line2D
import matplotlib.patheffects as pe
mpl.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'font.size':11,'text.color':'#17334a','axes.labelcolor':'#17334a','xtick.color':'#546878','ytick.color':'#546878'})
g=np.load('terrain9/vref_verified.npz')['grid'];d=np.load('terrain10/direct_verified.npz')['grid']
assert np.array_equal(g,np.load('terrain9/vote.npz')['grid']) and np.array_equal(d,np.load('terrain10/direct.npz')['grid'])
colors=['#edf1f4','#9edbc1','#f7df7c','#f89a45','#c93446']
cm=ListedColormap(colors);norm=BoundaryNorm([-1.5,-.5,20.5,40.5,98.5,100.5],5)
blue='#083bb0'
def draw(ax,z,bounds,route=True,lw=1.6):
 ax.imshow(z,origin='lower',interpolation='nearest',extent=(x,x+w*r,y,y+h*r),cmap=cm,norm=norm)
 ax.axis(bounds);ax.set_aspect('equal')
 if route:ax.plot(*xy[:,:2].T,color=blue,lw=lw,path_effects=[pe.withStroke(linewidth=lw+1.4,foreground='white')])
 for spine in ax.spines.values():spine.set_color('#ccd5da')
 ax.tick_params(length=3,labelsize=9)
def legend(fig,route=True):
 items=[Patch(color=c,label=t) for c,t in zip(colors,['未知','低代价 0–20','中代价 21–40','高代价 41–98','硬障碍 100（含膨胀）'])]
 if route:items.append(Line2D([],[],color=blue,lw=2,label='实走轨迹'))
 fig.legend(handles=items,loc='lower center',ncol=len(items),frameon=False,bbox_to_anchor=(.5,.008),fontsize=10,handlelength=1.5,columnspacing=1.55)
def mark(ax,p,txt,offset):
 ax.scatter(*p,s=37,c=blue,edgecolors='white',zorder=6)
 ax.annotate(txt,p,xytext=offset,textcoords='offset points',fontsize=10,weight='bold',bbox=dict(boxstyle='round,pad=.4',fc='white',ec='#c3d0da',alpha=.97),arrowprops=dict(arrowstyle='-',color='#28486c',lw=1.3),zorder=5)
fig,ax=plt.subplots(figsize=(13,8.3));fig.subplots_adjust(left=.055,right=.985,bottom=.11,top=.885)
fig.text(.054,.935,'W2  |  全局代价地图 · 采集路线全貌',fontsize=19,weight='bold')
fig.text(.055,.897,'2026-12-17   /   第一包 100027     •     第九轮候选  /processed_map     •     栅格 0.20 m     •     横轴 X、纵轴 Y（m）',fontsize=11)
draw(ax,g,[-12,134,-14,77])
for p,t0,off in [(xy[0,:2],'起点',(0,-38)),(xy[-1,:2],'终点',(-54,22)),(xy[2250,:2],'45 m 测试点',(21,-46)),((35.781,48.927),'西侧坡道',(-99,-5)),((43.55,55.29),'颠簸点',(0,52))]:mark(ax,p,t0,off)
legend(fig);fig.savefig('terrain10/overview.png',dpi=180);plt.close()
fig,ax=plt.subplots(figsize=(12.6,5.6),ncols=3);fig.subplots_adjust(left=.045,right=.987,bottom=.16,top=.81,wspace=.16)
fig.text(.043,.915,'局部放大  |  起点重建前后与西侧坡道',fontsize=18,weight='bold')
for a0,z,tit in zip(ax,[g,d,g],['起点 · 第九轮候选','起点 · 第十轮实测地面试验','西侧坡道 · 第九轮候选']):
 a0.set_title(tit,pad=10,fontsize=12)
 if a0!=ax[-1]:
  draw(a0,z,[-1.6,4.8,-3.2,3.2],True,1.25)
  a0.scatter(*xy[0,:2],marker='*',c='white',edgecolors=blue,s=170,zorder=5)
 else:
  draw(a0,z,[32.6,39,45.7,52.1],True,1.1)
  tr=np.loadtxt(src+'/trajectory_map.csv',delimiter=',',skiprows=1)
  tr=tr[(tr[:,0]-1797472827.2046>531)&(tr[:,0]-1797472827.2046<534)]
  pp=tr[:,1:3]+Rotation.from_quat(tr[:,4:]).apply([.1273,0,-.2511666667])[:,:2]
  u=np.argmin(np.linalg.norm(pp-[35.781,48.927],axis=1));v=pp[u+1]-pp[u-1];v/=np.linalg.norm(v)
  for shift in [-.12,0,.325]:a0.add_patch(Circle(pp[u]+shift*v,.30,fill=False,edgecolor='#0b1e34',lw=1.35,zorder=5))
  mark(a0,pp[u],'532.33 s',(23,48))
legend(fig);fig.savefig('terrain10/detail.png',dpi=170);plt.close()
fig,ax=plt.subplots(figsize=(13,10));fig.subplots_adjust(left=.055,right=.985,bottom=.09,top=.93)
draw(ax,g,[x,x+w*r,y,y+h*r],False);ax.set_title('第九轮候选  /processed_map   |   完整栅格范围   1836 × 1489',fontsize=16,pad=12)
legend(fig,False);fig.savefig('terrain10/full.png',dpi=220)
