"""Isolated W2 planner permission checks. No vehicle or tracking process."""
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


def main():
    p=argparse.ArgumentParser()
    p.add_argument('binary', type=Path)
    p.add_argument('profile', type=Path)
    p.add_argument('log', type=Path)
    p.add_argument('--guard-050',action='store_true',help='Expect the separate 0.50 m W2 cost guard')
    args=p.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='193' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('requires localhost-only domain 193')
    rclpy.init()
    node=rclpy.create_node('check_turn_'+str(os.getpid()))
    prefix='/offline_'+str(os.getpid())
    topics={'tf':'/tf','wheel':'/chassis/measured_twist','odom':'/odom_by_imu_gnss',
            'ndt':'/ndt_out/ndt_pose','grid':'/grid_cost_map/local_occupancy_grid_map',
            'path':'/global_planning/path','mode':'/local_planning/navigation_fallback'}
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
    modes=[]
    node.create_subscription(NavigationFallback,prefix+topics['mode'],lambda m:modes.append(m.mode),50)
    result={}
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.005)
    def phase(name,cells,angle=None,drift=0.0):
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
        for i in range(15):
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
        result[name]=modes[-4:]
    with args.log.open('w') as log:
        proc=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
        try:
            deadline=time.monotonic()+8
            while not all(x.get_subscription_count() for x in [wheel,tf,odom,ndt,grid,route]):
                if proc.poll() is not None or time.monotonic()>deadline:
                    raise RuntimeError('planner startup failed, see '+str(args.log))
                spin(.05)
            phase('warmup',[])
            exterior=[(49,47,-1)]
            phase('inner_unknown',[(51,51,-1)],77)
            phase('exterior_unknown',exterior,77)
            phase('outer_high',[(49,47,51)],158)
            phase('revoke_inner_high',[(49,48,51)])
            phase('restart_77',exterior,77)
            phase('revoke_corner',[(51,51,100)])
            phase('turn_158',exterior,158)
            phase('revoke_drift',exterior,drift=.06)
            for name,samples in result.items():
                active = name in ('exterior_unknown','turn_158','restart_77')
                expected = 3 if active or (args.guard_050 and name=='outer_high') else 0
                assert samples==[expected]*4,(name,samples)
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()
    print(json.dumps(result))


if __name__=='__main__':
    main()
