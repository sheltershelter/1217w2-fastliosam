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
    def phase(name,cells,angle=None,drift=0.0,turning=False):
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
        for i in range(32 if name=='warmup' else 15):
            stamp=node.get_clock().now().to_msg()
            tr=TransformStamped()
            tr.header.stamp, tr.header.frame_id, tr.child_frame_id=stamp,'map','veh'
            tr.transform.rotation.w=1.
            tr.transform.translation.x=drift
            tf.publish(TFMessage(transforms=[tr]))
            w=TwistStamped()
            w.header.stamp,w.header.frame_id=stamp,'base_link'
            wheel.publish(w)
            n=PoseStamped()
            n.header.stamp,n.header.frame_id=stamp,'map'
            n.pose.position.x=drift
            n.pose.orientation.w=1.
            ndt.publish(n)
            spin(.012)
            o=Odometry()
            o.header.stamp,o.header.frame_id=stamp,'map'
            odom.publish(o)
            field.header.stamp=stamp
            grid.publish(field)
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
            while not all(x.get_subscription_count() for x in [wheel,tf,odom,ndt,grid,route,goal]):
                if proc.poll() is not None or tracker.poll() is not None or time.monotonic()>deadline:
                    raise RuntimeError('planner startup failed, see '+str(args.log))
                spin(.05)
            phase('warmup',[])
            phase('inner_unknown',[(51,51,-1)],77,turning=True)
            phase('clear',[],77,turning=True)
            phase('observed_drift',[],drift=.073,turning=True)
            for j in range(1,6):
                phase(f'clear_{j*10}cm',[],drift=j/10,turning=True)
            phase('over_limit',[],drift=.501)
            phase('lock',[])
            phase('turn_158',[],158,turning=True)
            phase('corner',[(51,51,100)])
            phase('clear_after_stop',[])
            phase('restart',[],77,turning=True)
            phase('offset',[],drift=.1,turning=True)
            phase('offset_unknown',[(49,47,-1)],drift=.1,turning=True)
            phase('unknown_and_hard',[(49,47,-1),(51,51,51)],drift=.1)
            phase('unknown_center',[(50,50,-1)],77,drift=.1,turning=True)
            phase('over_20_percent',[(50,50,-1),(51,51,-1)],drift=.1,turning=True)
            rear=[(r,c,-1) for r in (48,49,50) for c in (48,49)]
            phase('rear_six_unknown',rear,-177,turning=True)
            phase('rear_new_51',rear+[(49,48,51)])
            phase('rear_latched',rear)
            phase('rear_new_goal',rear,173,turning=True)
            phase('rear_new_100',rear+[(50,49,100)])
            phase('all_unknown',[(r,c,-1) for r in range(46,54) for c in range(46,54)],77)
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
