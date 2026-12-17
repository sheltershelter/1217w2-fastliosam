"""Plot original (unrotated) cells and measured global routes in the vehicle frame."""
from inputs import *
from local_ab import rotation
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch,Rectangle
from matplotlib.lines import Line2D
from matplotlib.colors import ListedColormap
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'font.size':11,'text.color':'#17304a','axes.titlecolor':'#17304a'})
d=read('141441')
all_cases=list(cases(d))
choice=[(1,'目标 1   右转 53°'),(4,'目标 4   左转 132°'),(6,'目标 6   左转 147°')]
stamps=[ts(next(m for _,m in d['/local_planning/navigation_fallback'] if m.mode==3 and m.goal_stamp==all_cases[i-1][4].header.stamp).ndt_pose.header.stamp) for i,_ in choice]
layers=normal_maps(stamps)
fig,axs=plt.subplots(1,3,figsize=(12,5.3))
fig.subplots_adjust(top=.8,bottom=.18,left=.042,right=.99,wspace=.12)
fig.text(.04,.922,'原地对准开始时，全局路径会经过哪些局部障碍？',fontsize=17,weight='bold')
fig.text(.04,.863,'每个目标的首张许可地图   ·   车头朝上，左后方在图中左下角   ·   坐标单位为米',fontsize=11)
colors=['#f6f8fa','#d8e0e7','#ffcb87','#bd4336']
for ax,stamp,(i,label) in zip(axs,stamps,choice):
    xy=all_cases[i-1][2]
    tr=next(tr.transform for _,m in d['/tf'] for tr in m.transforms if tr.child_frame_id=='veh' and ts(tr.header.stamp)==stamp)
    m=next(m for _,m in d['/grid_cost_map/local_occupancy_grid_map'] if ts(m.header.stamp)==stamp)
    grid=np.array(m.data).reshape(100,100)
    cls=np.where(grid>=99,np.where(layers[stamp][-1]>=.99,3,2),np.where(grid<0,1,0))
    ax.imshow(cls[::-1].T,origin='lower',extent=[-15,15,-15,15],cmap=ListedColormap(colors),vmin=0,vmax=3,interpolation='nearest')
    pts=(xy-[tr.translation.x,tr.translation.y])@rotation(yaw(tr.rotation))
    ax.plot(-pts[:,1],pts[:,0],color='#1555aa',lw=2.7,marker='o',markersize=3)
    t=np.linspace(0,math.pi/2,81)
    ax.plot(-2.5*np.cos(t),-2.5*np.sin(t),'--',color='#42576c',lw=1.3)
    ax.add_patch(Rectangle((-.22,-.30),.44,.6,facecolor='#17304a',edgecolor='white',zorder=4))
    ax.annotate('',xy=(0,.29),xytext=(0,-.20),arrowprops=dict(arrowstyle='->',color='white',lw=2),zorder=5)
    ax.set(xlim=(-2.7,2.7),ylim=(-2.7,2.7),xticks=range(-2,3),yticks=range(-2,3))
    ax.set_title(label,fontsize=13,weight='bold')
    ax.tick_params(length=0,colors='#465d74',labelsize=9)
    for spine in ax.spines.values(): spine.set_color('#ced7e1')
items=[Line2D([],[],color='#1555aa',lw=3,label='录包全局路径'),Patch(color=colors[3],label='膨胀前硬格'),Patch(color=colors[2],label='膨胀新增硬格'),Patch(color=colors[1],label='未知格'),Line2D([],[],ls='--',color='#42576c',label='左后方 2.5 m 边界')]
fig.legend(handles=items,ncol=5,loc='lower center',bbox_to_anchor=(.5,.025),frameon=False)
fig.savefig(Path(__file__).with_name('handoff.png'),dpi=145)
