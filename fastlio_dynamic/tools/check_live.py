"""Receive-only test. Works with the sensor driver or a replay of the raw topics."""
from collections import defaultdict
import math
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Imu, NavSatFix
from common import LIDAR, IMU, GNSS, check_fields
import numpy as np

rclpy.init(args=[])
node=rclpy.create_node("fastlio_input_check")
stamps=defaultdict(list)
valid=defaultdict(int)
types={LIDAR:PointCloud2, IMU:Imu, GNSS:NavSatFix}

def on_data(topic,m):
    t=m.header.stamp.sec + m.header.stamp.nanosec/1e9
    stamps[topic].append(t)
    if topic==LIDAR:
        check_fields(m)
        ts=next(f.offset for f in m.fields if f.name=="timestamp")
        a=np.ndarray((m.height,m.width),dtype=">f8" if m.is_bigendian else "<f8",
                     buffer=m.data,offset=ts,strides=(m.row_step,m.point_step))
        a=a[np.isfinite(a)]
        good=len(a)>10 and np.ptp(a)>1e-5 and abs(float(np.median(a))-t)<.5
    elif topic==IMU:
        q=m.orientation
        good=.9<math.sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z)<1.1
    else:
        good=m.status.status>=0 and np.isfinite([m.latitude,m.longitude,m.altitude]).all()
    valid[topic]+=int(good)

for topic, cls in types.items():
    node.create_subscription(cls, topic, lambda m,t=topic:on_data(t,m), qos_profile_sensor_data)
print("正在检查 6 秒传感器数据…",flush=True)
deadline=time.monotonic()+6
try:
    while time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.1)
    ok=True
    for t in types:
        a=stamps[t]
        hz=(len(a)-1)/(a[-1]-a[0]) if len(a)>1 and a[-1]>a[0] else 0
        gap=max(np.diff(a),default=0)
        print(f"{t}  收到 {len(a)} 帧，有效 {valid[t]} 帧，约 {hz:.1f} Hz，最大间隔 {gap:.3f} s")
        ok=ok and len(a)>5 and valid[t]>.8*len(a) and hz>0 and np.all(np.diff(a)>0)
    if ok:
        ok=max(x[-1] for x in stamps.values())-min(x[-1] for x in stamps.values())<.5
    if not ok:
        raise SystemExit("输入不全、时钟异常或有效数据不足。请检查网卡地址、端口、时间戳和惯导状态。")
    print("三路输入初检通过。定位仍需在地图覆盖区核对位姿和点云。")
finally:
    node.destroy_node()
    rclpy.shutdown()
