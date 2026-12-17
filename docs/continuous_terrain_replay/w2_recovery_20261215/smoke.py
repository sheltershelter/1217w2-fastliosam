"""Isolated planner + tracker, synthetic TF feedback. No chassis."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, TwistStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as Route
from tf2_msgs.msg import TFMessage
from common.msg import NavigationFallback
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


def main():
    p=argparse.ArgumentParser()
    p.add_argument('binary', type=Path)
    p.add_argument('tracking', type=Path)
    p.add_argument('profile', type=Path)
    p.add_argument('log', type=Path)

    args=p.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='193' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('requires localhost-only domain 193')
    rclpy.init()
    node=rclpy.create_node('check_turn_'+str(os.getpid()))
    prefix='/offline_'+str(os.getpid())
    topics={'tf':'/tf','wheel':'/chassis/measured_twist','odom':'/odom_by_imu_gnss',
            'ndt':'/ndt_out/ndt_pose','grid':'/grid_cost_map/local_occupancy_grid_map',
            'path':'/global_planning/path','mode':'/local_planning/navigation_fallback'}
    topics.update(goal='/move_base_simple/goal',cmd='/cmd_vel',brake='/brake')
    command=[str(args.binary),'--ros-args','--params-file',str(args.profile)]
    for topic in list(topics.values())+['/tf_static','/ins/heading_invalid','/grid_cost_map/local_grid_map']:
        command+=['-r',topic+':='+prefix+topic]
    def publisher(msg,name):
        qos=QoSProfile(depth=3)
        if name=='path':
            qos.durability=DurabilityPolicy.TRANSIENT_LOCAL
        return node.create_publisher(msg,prefix+topics[name],qos)
    wheel=publisher(TwistStamped,'wheel')
    tf=publisher(TFMessage,'tf')
    ndt=publisher(PoseStamped,'ndt')
    odom=publisher(Odometry,'odom')
    grid=publisher(OccupancyGrid,'grid')
    route=publisher(Route,'path')
    goal=publisher(PoseStamped,'goal')
    cmds=[]
    brakes=[]
    node.create_subscription(Twist,prefix+topics['cmd'],lambda m:cmds.append((m.linear.x,m.angular.z)),50)
    node.create_subscription(Bool,prefix+topics['brake'],lambda m:brakes.append(m.data),50)
    modes=[]
    node.create_subscription(NavigationFallback,prefix+topics['mode'],lambda m:modes.append(m.mode),50)
    result={}
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.005)
    def phase(name,cells,angle=None,drift=0.0,turning=False, drop=False, speed=0., ticks=23, yaw_rate=0., ramp=False, drop_ndt=False, drop_wheel=False):
        if angle is not None:
            msg=Route()
            msg.header.frame_id='map'
            msg.header.stamp=node.get_clock().now().to_msg()
            a=math.radians(angle)
            for i in range(60):
                pose=PoseStamped()
                pose.header=msg.header
                pose.pose.position.x=.15*i*math.cos(a)
                pose.pose.position.y=.15*i*math.sin(a)
                pose.pose.orientation.w=1.
                msg.poses.append(pose)
            goal.publish(msg.poses[-1])
            route.publish(msg)
        field=OccupancyGrid()
        field.header.frame_id='veh'
        field.info.height=field.info.width=100
        field.info.resolution=.30
        field.info.origin.position.x=field.info.origin.position.y=-15.
        field.info.origin.orientation.w=1.
        field.data=[0]*10000
        for r,c,value in cells:
            field.data[r*100+c]=value
        modes.clear()
        cmds.clear()
        brakes.clear()
        for i in range(32 if name=='warmup' else ticks):
            stamp=node.get_clock().now().to_msg()
            if ramp: drift=.055*i
            tr=TransformStamped()
            tr.header.stamp, tr.header.frame_id, tr.child_frame_id=stamp,'map','veh'
            tr.transform.rotation.w=1.
            tr.transform.translation.x=drift
            tf.publish(TFMessage(transforms=[tr]))
            w=TwistStamped()
            w.header.stamp,w.header.frame_id=stamp,'base_link'
            w.twist.linear.x=speed
            w.twist.angular.z=yaw_rate
            if not drop_wheel: wheel.publish(w)
            n=PoseStamped()
            n.header.stamp,n.header.frame_id=stamp,'map'
            n.pose.position.x=drift
            n.pose.orientation.w=1.
            if not drop_ndt: ndt.publish(n)
            spin(.012)
            o=Odometry()
            o.header.stamp,o.header.frame_id=stamp,'map'
            o.twist.twist.linear.x=.088
            odom.publish(o)
            field.header.stamp=stamp
            if not drop: grid.publish(field)
            spin(.042)
        print(name,modes,flush=True)
        assert len(modes)>=4, name
        result[name]=[modes[-3:],cmds[-3:],brakes[-3:]]
        assert len(cmds)>=4 and len(brakes)>=4 and all(v==0 and abs(w)<=.18001 for v,w in cmds)
        assert modes[-3:]==[3 if turning else 0]*3,name
        assert brakes[-3:]==[not turning]*3 and all((abs(w)>0)==turning for v,w in cmds[-3:]), (name,result[name])
    with args.log.open('w') as log:
        proc=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
        tracker=subprocess.Popen([str(args.tracking)]+command[1:],stdout=log,stderr=subprocess.STDOUT)
        try:
            deadline=time.monotonic()+8
            while not (all(x.get_subscription_count() >= 2 for x in [wheel,tf,odom,ndt,route]) and
                       all(x.get_subscription_count() for x in [grid,goal])):
                if proc.poll() is not None or tracker.poll() is not None or time.monotonic()>deadline:
                    raise RuntimeError('planner startup failed, see '+str(args.log))
                spin(.05)
            phase('warmup',[])
            blind=[(r,c,-1) for r in range(46,54) for c in range(46,54)]
            phase('blind_start',blind,152)
            phase('ins_noise',[],178,turning=True)
            phase('map_timeout',[],drop=True)
            phase('still_spinning',[],yaw_rate=.12)
            phase('fresh_again',[],turning=True,ticks=45)
            phase('unknown_during_turn',blind)
            phase('resweep_after_unknown',[],turning=True,ticks=45)
            phase('third_interruption',blind)
            phase('retry_limit',[])
            phase('new_goal',[],165,turning=True)
            phase('pause_before_hard',blind)
            phase('hard_during_recheck',[(49,49,51)])
            phase('hard_latched',[])
            phase('restart',[],150,turning=True)
            phase('drift_limit',[],drift=.501)
            phase('drift_latched',[])
            phase('wheel_moving',[],145,speed=.1001)
            phase('yaw_over_limit',[],145,yaw_rate=-.1001)
            phase('wheel_boundary',[],145,speed=-.10,yaw_rate=.10,turning=True)
            phase('wheel_dropout',[],drop_wheel=True)
            phase('stationary',[],145,turning=True)
            phase('ndt_stale',[],drop_ndt=True)
            phase('ndt_recovered',[],turning=True,ticks=46)
            phase('long_outage',[],drop=True,ticks=75)
            phase('outage_latched',[])
            phase('position_moving',[],155,ramp=True)
            phase('position_settled',[],drift=1.21,turning=True)
        finally:
            tracker.terminate()
            proc.terminate()
            tracker.wait(timeout=5)
            proc.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()
    print(json.dumps(result))


if __name__=='__main__':
    main()
