"""Offline SQLite read only. Run from ros2_ws after sourcing Humble + W2."""
import sqlite3, math, json, bisect, collections, datetime, sys
from pathlib import Path
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from collections import Counter
def ts(st): return st.sec+st.nanosec*1e-9
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def wrap(d): return math.degrees(math.remainder(d,math.tau))
def fmt(t):return datetime.datetime.fromtimestamp(t,datetime.timezone(datetime.timedelta(hours=8))).strftime('%H:%M:%S.%f')[:-3]
def read(tag):
    names='''/ins/heading_invalid /chassis/state /chassis/measured_twist /tracking/state /tracking/metrics /tracking/input_timing /local_planning/input_timing /brake /cmd_vel /local_planning/curve_profiled_path /local_planning/navigation_fallback /move_base_simple/goal /global_planning/path /rosout /tf /tf_static /ndt_out/ndt_pose /grid_cost_map/local_occupancy_grid_map /odom_by_imu_gnss'''.split()
    data=collections.defaultdict(list)
    for f in sorted(Path('bags/W2_navigation_20261216_'+tag).glob('*.db3')):
        db=sqlite3.connect(f.as_uri()+'?mode=ro' if f.is_absolute() else f.resolve().as_uri()+'?mode=ro',uri=True)
        types={i:(n,get_message(ty)) for i,n,ty in db.execute('select id,name,type from topics') if n in names}
        for t,i,arr in db.execute('select timestamp,topic_id,data from messages where topic_id in ('+','.join(map(str,types))+') order by timestamp'):
            n,ty=types[i]
            m=deserialize_message(arr,ty)
            data[n].append((t/1e9,m))
        db.close()
    for v in data.values(): v.sort(key=lambda a:a[0])
    return data
def subset(seq,a,b): return [(t,m) for t,m in seq if a<=t<b]
def last(seq,t): return seq[bisect.bisect_right(seq,t,key=lambda p:p[0])-1]
