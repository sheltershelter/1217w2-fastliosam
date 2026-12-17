"""Fit a local GNSS-to-map transform against optimized Online keyframes."""
from pathlib import Path
import argparse
import math
import sqlite3

import numpy as np
import yaml
from scipy.optimize import least_squares
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, NavSatFix
from common import digest, require, inspect_bag, IMU, GNSS


def extract(parts, cutoff):
    fixes, attitudes = [], []
    for db in parts:
        c=sqlite3.connect(db.as_uri()+"?mode=ro",uri=True)
        try:
            for name, cls in [(IMU,Imu), (GNSS,NavSatFix)]:
                rows=c.execute("SELECT data FROM messages WHERE topic_id IN "
                               "(SELECT id FROM topics WHERE name=?) ORDER BY timestamp", (name,))
                for data, in rows:
                    m=deserialize_message(data, cls)
                    t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
                    if t>=cutoff:
                        break
                    if name==GNSS:
                        xyz=(m.latitude,m.longitude,m.altitude)
                        if m.status.status>=0 and np.isfinite(xyz).all():
                            fixes.append((t,*xyz))
                    else:
                        q=m.orientation
                        if .9 < q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w < 1.1:
                            attitudes.append((t,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))))
        finally:
            c.close()
    require(len(fixes)>1 and len(attitudes)>1, "没有足够有效 GNSS 或绝对航向。")
    return np.array(sorted(fixes)), np.array(sorted(attitudes))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map",type=Path)
    parser.add_argument("bag",type=Path)
    parser.add_argument("seconds",type=float,nargs="?",default=100.)
    args=parser.parse_args()
    folder=args.map.resolve()
    pcd, poses, target = (folder/n for n in ("global.pcd","keyframe_pose.txt","georeference.yaml"))
    require(not target.exists(), "标定文件已经存在，不覆盖。")
    require(pcd.is_file() and poses.is_file(), "请指定含 global.pcd 和 keyframe_pose.txt 的建图结果目录。")
    parts,t0=inspect_bag(args.bag.resolve(),True)
    k=np.loadtxt(poses,ndmin=2)
    cutoff=t0+args.seconds
    g,imu=extract(parts,cutoff)
    k=k[(k[:,0]<cutoff)&(k[:,0]>=max(g[0,0],imu[0,0]))&(k[:,0]<=min(g[-1,0],imu[-1,0]))]
    for stamps in (g[:,0],imu[:,0]):
        i=np.searchsorted(stamps,k[:,0]).clip(1,len(stamps)-1)
        k=k[(stamps[i]-stamps[i-1])<.5]
    require(len(k)>=12 and np.ptp(np.unwrap(k[:,6]))>.5 and np.linalg.norm(np.ptp(k[:,1:3],axis=0))>8,
            "匹配关键帧、行驶距离或转角不足。请用同次建图录包，选择包含转弯的更长标定时段。")
    lat,lon,alt=g[0,1:4]
    interp=lambda v:np.interp(k[:,0],g[:,0],v)
    e=(interp(g[:,2])-lon)*111320*np.cos(np.radians(lat))
    n=(interp(g[:,1])-lat)*111132
    yi=np.interp(k[:,0],imu[:,0],np.unwrap(imu[:,1]))
    bias=np.angle(np.mean(np.exp(1j*(k[:,6]-yi))))
    y=yi+bias
    def residual(v):
        a,tx,ty,lx,ly=v
        return np.column_stack((tx+np.cos(a)*e-np.sin(a)*n+np.cos(y)*lx-np.sin(y)*ly-k[:,1],
                                ty+np.sin(a)*e+np.cos(a)*n+np.sin(y)*lx+np.cos(y)*ly-k[:,2])).ravel()
    fit=least_squares(residual,[bias,0,0,0,0],loss="soft_l1",f_scale=.15)
    a,tx,ty,lx,ly=fit.x
    rms=float(np.sqrt(np.mean(np.sum(residual(fit.x).reshape(-1,2)**2,axis=1))))
    print("参与拟合的关键帧",len(k),"平面拟合残差 RMS %.3f m（不代表独立定位精度）"%rms)
    require(fit.success and np.linalg.matrix_rank(fit.jac)==5 and rms<.5,
            "标定未收敛、轨迹退化或拟合残差过大，未写入。请检查时间同步与 GNSS 质量。")
    tz=np.median(k[:,3]-(interp(g[:,3])-alt))
    meta=dict(map_sha256=digest(pcd),georeference=[float(v) for v in (lat,lon,alt,a,tx,ty,tz,bias,lx,ly)],
              fit_rms_m=rms, keyframes=len(k), training_seconds=args.seconds)
    with target.open("x") as stream:
        yaml.safe_dump(meta,stream)
    print("已保存配套标定",target)

if __name__=="__main__":
    main()
