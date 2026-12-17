import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'font.size':10,'axes.spines.top':False,'axes.spines.right':False})
f=np.load('field.npz');c=np.load('camera.npz');t=1797478432.500868805
r=f['rawstate'];u=r[:,0]-t;st=r[:,3].astype(int)
fig,ax=plt.subplots(6,1,figsize=(12,7),sharex=True,constrained_layout=True)
fig.suptitle('12 月 17 日 11:33:52  /  双包数据覆盖与惯导状态',fontsize=16)
v=lambda k:f[k][:,0]*1e-9-t
for a,name,ts,ymax in zip(ax,['相机 JPEG','雷达','原始 SYS_STATE','处理后 IMU','GNSS'],[c['compressed'][:,0]/1e9-t,v('rslidar_points_fairy'),u,v('raw_data'),v('gnss')],[30,10,100,100,100]):
 a.bar(np.arange(597)+.5,np.histogram(ts,np.arange(598))[0],width=1,color='#147d86' if ymax<100 or name.startswith('原始') else '#3e68ac')
 a.set_ylabel(name+'\n帧/秒',rotation=0,ha='right',va='center',labelpad=10);a.set_yticks([0,ymax]);a.set_ylim(0,ymax*1.23)
a=ax[-1];a.plot(u,(st>>4)&15,lw=1.5,color='#9b450c');a.set_yticks([3,5,6]);a.set_ylabel('原始定位状态',rotation=0,ha='right',va='center');a.set_xlabel('相对雷达惯导录包起点（秒）')
for a in ax:
 a.set_xticks(np.arange(0,601,50));a.grid(axis='x',alpha=.16);a.set_xlim(0,600)
 for z in [151.67,536.96]:a.axvline(z,lw=1,ls='--',color='#ad1c32')
ax[3].text(272,43,'约 344 秒没有 IMU 输出',ha='center',color='#ad1c32',fontsize=12)
ax[4].text(290,45,'7.57 秒后无 /gnss 输出，末段状态恢复到 6 后仍被拒绝',ha='center',color='#ad1c32',fontsize=11)
fig.savefig('timeline.png',dpi=145)
