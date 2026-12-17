"""Feed frozen, recorded alignment snapshots to a localhost-only tracker. No chassis."""
import json, os, sys, time, subprocess
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Path as Route, Odometry
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Bool
from common.msg import NavigationFallback
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from copy import deepcopy
here = Path(__file__).resolve().parent
sys.path.insert(0, str(here.parent/'w2_141441_20261214'))
from analyze import read, last, fmt

def ns(t):
    return t.sec*10**9+t.nanosec

def snapshot_rows():
    data=read('141441')
    timing=[json.loads(m.data) for _,m in data['/tracking/input_timing']]
    odom={ns(m.header.stamp):m for _,m in data['/odom_by_imu_gnss']}
    goals={ns(m.header.stamp):m for _,m in data['/move_base_simple/goal']}
    paths={ns(m.header.stamp):m for _,m in data['/global_planning/path'] if m.poses}
    tf={ns(m.transforms[0].header.stamp):m.transforms[0] for _,m in data['/tf']}
    for _,m in data['/tracking/metrics']:
        a=json.loads(m.data)
        if a['stop_reason']!='start alignment permission or sweep map stale':
            continue
        stamp=a['stamp_ns']
        t=stamp/1e9
        row=min(timing,key=lambda x:abs(x['stamp_ns']-stamp))
        assert abs(row['stamp_ns']-stamp)<10**6
        permit=last(data['/local_planning/navigation_fallback'],t)[1]
        assert permit.mode==3 and ns(permit.goal_stamp)==a['goal_stamp_ns']
        grid=ns(permit.ndt_pose.header.stamp)
        current=ns(last(data['/tf'],t)[1].transforms[0].header.stamp)
        # Recorded map -> odom is identity. Supply the equivalent map -> veh.
        transforms=TFMessage()
        for k in sorted({grid,current}):
            tr=deepcopy(tf[k])
            tr.header.frame_id='map'
            transforms.transforms.append(tr)
        clock=Clock()
        clock.clock.sec,clock.clock.nanosec=divmod(stamp,10**9)
        key=ns(permit.goal_stamp)
        yield dict(clock=clock,goal=goals[key],path=paths[key],tf=transforms,
                   ndt=last(data['/ndt_out/ndt_pose'],t)[1],odom=odom[row['odom_last_stamp_ns']],mode=permit)

def run(binary,profile,variant,log):
    assert variant in ['baseline','updated','installed']
    assert os.environ['ROS_LOCALHOST_ONLY']=='1' and os.environ['ROS_DOMAIN_ID']=='193'
    samples=list(snapshot_rows())
    assert len(samples)==9
    rclpy.init()
    node=rclpy.create_node('verify_alignment_'+str(os.getpid()))
    prefix='/verify_'+str(os.getpid())
    names=dict(clock='/clock',goal='/move_base_simple/goal',path='/global_planning/path',tf='/tf',
               ndt='/ndt_out/ndt_pose',odom='/odom_by_imu_gnss',mode='/local_planning/navigation_fallback',
               cmd='/cmd_vel',brake='/brake',metrics='/tracking/metrics',static='/tf_static',
               profile='/local_planning/curve_profiled_path',obs='/local_planning/obstacle_speed_limit',
               limit='/global_planning/replan_speed_limit')
    args=[binary,'--ros-args','--params-file',profile,'-p','use_sim_time:=true']
    for topic in names.values():args+=['-r',topic+':='+prefix+topic]
    pubs={}
    for k,typ in dict(clock=Clock,goal=PoseStamped,path=Route,tf=TFMessage,ndt=PoseStamped,
                      odom=Odometry,mode=NavigationFallback).items():
        qos=QoSProfile(depth=3)
        if k=='path': qos.durability=DurabilityPolicy.TRANSIENT_LOCAL
        pubs[k]=node.create_publisher(typ,prefix+names[k],qos)
    cmds=[]; brakes=[]; results=[]
    node.create_subscription(Twist,prefix+names['cmd'],lambda m:cmds.append([m.linear.x,m.angular.z]),20)
    node.create_subscription(Bool,prefix+names['brake'],lambda m:brakes.append(m.data),20)
    def spin(seconds):
        until=time.monotonic()+seconds
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.003)
    with open(log,'w') as out:
        proc=subprocess.Popen(args,stdout=out,stderr=subprocess.STDOUT)
        try:
            until=time.monotonic()+8
            while not all(p.get_subscription_count() for p in pubs.values()):
                assert proc.poll() is None and time.monotonic()<until, 'startup failed'
                spin(.03)
            for sample in samples:
                for k in ['clock','tf','goal','path']: pubs[k].publish(sample[k])
                spin(.10)
                cmds.clear(); brakes.clear()
                for _ in range(10):
                    for k in ['ndt','odom','mode']: pubs[k].publish(sample[k])
                    spin(.03)
                assert len(cmds)>=4 and len(brakes)>=4
                now=ns(sample['clock'].clock)
                result=dict(time=fmt(now/1e9),odom=sample['odom'].twist.twist.linear.x,
                            map_age_ms=(now-ns(sample['mode'].ndt_pose.header.stamp))/1e6,
                            last_commands=cmds[-3:],last_brake=brakes[-3:])
                print(result,flush=True)
                results.append(result)
                assert all(v==0 and abs(w)<=.180001 for v,w in cmds)
                blocked=variant=='baseline'
                assert brakes[-3:]==[blocked]*3 and all((w==0)==blocked for v,w in cmds[-3:])
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()
    (here/(variant+'.json')).write_text(json.dumps(results,indent=2)+'\n')

if __name__=='__main__': run(*sys.argv[1:])
