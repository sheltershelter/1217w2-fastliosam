"""Exercise installed W2 local planning and tracking on synthetic inputs only."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from ament_index_python.packages import get_package_prefix
from common.msg import CurveProfiledPath, NavigationFallback
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as Route
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage


def main():
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '196':
        raise RuntimeError('Run only on localhost, domain 196')
    root = Path.home()/'.cache/scout-continuous-w2/install'
    for pkg in ('common', 'tracking', 'local_planning'):
        if Path(get_package_prefix(pkg)) != root/pkg:
            raise RuntimeError('Incorrect W2 prefix for '+pkg)
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    config = root/'common/share/common/config/scout_mini_continuous_trial.yaml'
    topics = ['/cmd_vel','/brake','/tf','/tf_static','/chassis/measured_twist',
              '/ndt_out/ndt_pose','/odom_by_imu_gnss','/grid_cost_map/local_occupancy_grid_map',
              '/grid_cost_map/local_grid_map','/ins/heading_invalid','/global_planning/path',
              '/move_base_simple/goal','/tracking/state','/global_planning/replan_speed_limit',
              '/local_planning/navigation_fallback','/local_planning/curve_profiled_path',
              '/local_planning/pdt_path_in_map','/local_planning/speed_profiled_path',
              '/local_planning/speed_limited_path','/local_planning/obstacle_speed_limit']
    ns = '/offline_w2_chain_'+str(os.getpid())
    args = ['--ros-args','--params-file',str(config)]
    for topic in topics:
        args.extend(['-r',topic+':='+ns+topic])
    rclpy.init()
    node = rclpy.create_node('offline_w2_observer_'+str(os.getpid()))
    processes = []
    logs = []
    def publisher(cls, name, qos=5):
        return node.create_publisher(cls,ns+name,qos)
    tf = publisher(TFMessage,'/tf')
    ndt = publisher(PoseStamped,'/ndt_out/ndt_pose')
    odom = publisher(Odometry,'/odom_by_imu_gnss')
    wheel = publisher(TwistStamped,'/chassis/measured_twist')
    local_map = publisher(OccupancyGrid,'/grid_cost_map/local_occupancy_grid_map')
    goal = publisher(PoseStamped,'/move_base_simple/goal')
    route = publisher(Route,'/global_planning/path',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    cmds, brakes, profiles, modes, states = [], [], [], [], []
    for cls, name, dest in [(Twist,'/cmd_vel',cmds),(Bool,'/brake',brakes),
                            (CurveProfiledPath,'/local_planning/curve_profiled_path',profiles),
                            (NavigationFallback,'/local_planning/navigation_fallback',modes),
                            (String,'/tracking/state',states)]:
        node.create_subscription(cls,ns+name,dest.append,50)
    def spin(duration):
        end=time.monotonic()+duration
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.004)
    grid=OccupancyGrid()
    grid.header.frame_id='veh'
    grid.info.width=grid.info.height=100
    grid.info.resolution=.3
    grid.info.origin.position.x=grid.info.origin.position.y=-15.
    grid.info.origin.orientation.w=1.
    grid.data=[0]*10000
    # Same 5 m reference and short bar as open-loop case 5157.
    for row in (49,50):
        grid.data[row*100+57]=100
    def feed(frames):
        for _ in range(frames):
            stamp=node.get_clock().now().to_msg()
            tr=TransformStamped()
            tr.header.stamp=stamp
            tr.header.frame_id='map'
            tr.child_frame_id='veh'
            tr.transform.rotation.w=1.
            tf.publish(TFMessage(transforms=[tr]))
            pose=PoseStamped()
            pose.header=tr.header
            pose.pose.orientation.w=1.
            ndt.publish(pose)
            speed=TwistStamped()
            speed.header.stamp=stamp
            speed.header.frame_id='base_link'
            wheel.publish(speed)
            spin(.012)
            o=Odometry()
            o.header=tr.header
            odom.publish(o)
            grid.header.stamp=stamp
            local_map.publish(grid)
            spin(.038)
    try:
        if node.count_publishers('/cmd_vel') or node.count_publishers('/brake'):
            raise RuntimeError('Domain already in use')
        for pkg,exe in [('local_planning','local_planning'),('tracking','main_path_follow')]:
            logs.append((out/(pkg+'.log')).open('w'))
            processes.append(subprocess.Popen([str(root/pkg/'lib'/pkg/exe),*args],
                             stdout=logs[-1],stderr=subprocess.STDOUT))
        end=time.monotonic()+10
        while not (all(p.get_subscription_count() for p in (route,goal,local_map,wheel)) and
                   all(p.get_subscription_count()>=2 for p in (tf,odom,ndt)) and
                   node.count_subscribers(ns+'/local_planning/curve_profiled_path')>=2 and cmds and brakes):
            if time.monotonic()>end or any(p.poll() is not None for p in processes):
                raise RuntimeError('W2 test endpoints unavailable')
            spin(.05)
        if node.count_publishers('/cmd_vel') or node.count_publishers('/brake'):
            raise RuntimeError('Test outputs not isolated')
        feed(10)
        assert not any(c.linear.x or c.angular.z for c in cmds) and all(b.data for b in brakes)
        target=PoseStamped()
        target.header.frame_id='map'
        target.header.stamp=node.get_clock().now().to_msg()
        target.pose.position.x=5.
        target.pose.orientation.w=1.
        path=Route()
        path.header=target.header
        for i in range(-4,21):
            p=PoseStamped()
            p.header=target.header
            p.pose.position.x=i*.25
            p.pose.orientation.w=1.
            path.poses.append(p)
        goal.publish(target)
        route.publish(path)
        feed(27)
        moving=[c for c in cmds if c.linear.x>1e-6]
        valid=[p for p in profiles if p.slow_curve and p.trajectory.path.header.stamp==target.header.stamp
               and p.trajectory.path.poses]
        print('profiles',len(valid),'commands',len(moving),'state',states[-1].data,flush=True)
        assert len(valid)>=5 and len(moving)>=10 and not brakes[-1].data
        assert len({(p.trajectory.map_stamp.sec,p.trajectory.map_stamp.nanosec) for p in valid})>=5
        vcap=min(p.speed_cap_mps for p in valid)
        acap=min(p.acceleration_cap_mps2 for p in valid)
        peak=max(c.linear.x for c in moving)
        assert .05<peak<=vcap+1e-6 and vcap<=.200001
        max_dv=max((c.linear.x-prev.linear.x)*20 for prev,c in zip(cmds,cmds[1:]))
        max_dw=max(abs(c.angular.z-prev.angular.z)*20 for prev,c in zip(cmds,cmds[1:]))
        assert max_dv<=acap+1e-5 and max_dw<=.30001
        assert all(abs(c.angular.z)<=.300001 for c in moving)
        # A new hard return at the front of the vehicle must revoke tracking.
        grid.data[50*100+51]=100
        split=len(cmds)
        feed(16)
        assert len(cmds)-split>=6 and all(c==Twist() for c in cmds[-6:])
        assert all(b.data for b in brakes[-6:]) and all(m.mode==NavigationFallback.BLOCKED for m in modes[-3:])
        assert all(not p.trajectory.path.poses for p in profiles[-3:])
        result=dict(case=5157,stationary_synthetic_feedback=True,nonempty_slow_profiles=len(valid),
                    positive_commands=len(moving),peak_command_mps=peak,profile_cap_mps=vcap,
                    acceleration_cap_mps2=acap,max_positive_command_step_mps2=max_dv,
                    max_abs_yaw_command_step_radps2=max_dw,hard_obstacle_blocked=True,
                    final_six_zero_and_braking=True,offline_namespace=ns)
        (out/'result.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result))
    finally:
        for proc in processes:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
        for proc in processes:
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.terminate()
                proc.wait(timeout=5)
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
