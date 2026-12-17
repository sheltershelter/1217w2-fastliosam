from data import *
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap,BoundaryNorm
from matplotlib.patches import Patch,Circle,Rectangle
from matplotlib.lines import Line2D
import matplotlib.patheffects as pe
mpl.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'font.size':11,'text.color':'#17334a','axes.labelcolor':'#17334a','xtick.color':'#546878','ytick.color':'#546878'})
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
g=np.load('processed_map.npz')['grid']
assert np.array_equal(g,np.load('terrain9/vote.npz')['grid'])
vals=g[j,i]
print('length',s[-1],'hard_pct',100*(vals==100).mean(),'unknown_pct',100*(vals<0).mean(),'start,end',vals[0],vals[-1])
u=np.diff(np.r_[0,(vals==100).astype(int),0])
parts=sorted(zip(np.where(u==1)[0],np.where(u==-1)[0]),key=lambda z:z[0]-z[1])
print('longest',[(round(ss[p],2),round(.02*(q-p),2)) for p,q in parts[:8]])
print('cells by cost',np.histogram(g,bins=[-2,0,21,41,99,101])[0])
def overview(route):
 fig,ax=plt.subplots(figsize=(15,7.9));fig.subplots_adjust(left=.05,right=.985,bottom=.115,top=.87)
 fig.text(.05,.932,'第三包   |   全局代价地图'+('与采集轨迹' if route else ''),fontsize=20,weight='bold')
 fig.text(.05,.89,'2026-12-17   12:32:04     /     第九轮离线候选     /     栅格 0.20 m     /     地图坐标 X、Y（m）',fontsize=11)
 draw(ax,g,[-20,228,-35,71],route,1.3)
 ax.set_xticks(np.arange(-20,229,20))
 if route:
  for k,lab,offset in [(0,'起点',(-23,41)),(len(ss)-1,'终点',(14,-35)),(5000,'100 m',(5,34)),(10000,'200 m',(-68,14)),(15000,'300 m',(14,-35)),(20000,'400 m',(-5,-31)),(25000,'500 m',(19,-29))]:
   mark(ax,xy[k,:2],lab,offset)
  for q in [45,150,237,345,453,514]:
   ax.annotate('',xy[q*50+80,:2],xy[q*50-80,:2],arrowprops=dict(arrowstyle='-|>',color=blue,lw=2,mutation_scale=14))
 legend(fig,route);fig.savefig('overview.png' if route else 'cost.png',dpi=190);plt.close()
overview(True);overview(False)
fig,ax=plt.subplots(figsize=(14,11.6));fig.subplots_adjust(left=.05,right=.985,bottom=.075,top=.94)
draw(ax,g,[x,x+w*r,y,y+h*r],False);ax.set_title('第三包   /processed_map    |    完整栅格范围   1809 × 1490',fontsize=16,pad=12)
legend(fig,False);fig.savefig('full.png',dpi=205);plt.close()
chosen=[]
for p,q in parts:
 k0=(p+q)//2
 if all(np.linalg.norm(xy[k0,:2]-xy[k1,:2])>17 for k1 in chosen):chosen.append(k0)
 if len(chosen)==3:break
fig,axes=plt.subplots(1,3,figsize=(14.4,5.7));fig.subplots_adjust(left=.045,right=.985,bottom=.17,top=.8,wspace=.16)
fig.text(.042,.914,'第三包   |   实走轨迹与硬障碍重叠处',fontsize=18,weight='bold')
for ax,k0 in zip(axes,chosen):
 cx,cy=xy[k0,:2]
 draw(ax,g,[cx-7,cx+7,cy-7,cy+7],True,1.3)
 ax.set_title(f'累计 {ss[k0]:.1f} m   /   ({cx:.1f}, {cy:.1f})',pad=9)
 ax.add_patch(Circle((cx,cy),.82,fill=False,ec='#172635',lw=1.5,zorder=5))
legend(fig,True);fig.savefig('details.png',dpi=175)
