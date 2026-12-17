"""Localhost-only isolated global planner replay. No controller or vehicle topics."""
import os
from pathlib import Path
import math
import subprocess
import time
import json
import argparse

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path as Route
from tf2_msgs.msg import TFMessage


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('binary', type=Path)
    parser.add_argument('--single-corridor',action='store_true')
    parser.add_argument('--soft',action='store_true')
    parser.add_argument('--static',action='store_true')
    args = parser.parse_args()
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '197':
        raise RuntimeError('Use localhost only and isolated domain 197')
    root = Path(__file__).resolve().parents[3]
    from inputs import CONFIG, cases as recorded, get_grid, read, maps, last
    out=Path.cwd()
    os.chdir(root)
    config = CONFIG
    grid=get_grid()
    grids=maps()
    cases=[(v[0],v[3]) for v in recorded(read("141441"))]
    os.chdir(out)
    prefix = '/offline_141441_'+str(os.getpid())
    names = {'/tf':'tf','/tf_static':'tf_static','/grid_cost_map/global_occupancy_grid_map':'grid',
             '/move_base_simple/goal':'goal','/global_planning/path':'path'}
    opts = ['--ros-args', '-r', '__node:=global_planning','--params-file',str(config)]
    opts += ['-p', 'enable_corridor_retry:='+str(not args.single_corridor).lower(),
                 '-p', 'enable_soft_curvature_retry:='+str(args.soft).lower()]
    for topic,short in names.items():
        opts += ['-r',topic+':='+prefix+'/'+short]
    rclpy.init()
    node = rclpy.create_node('offline_global_141441')
    results = []
    qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    mp = node.create_publisher(OccupancyGrid,prefix+'/grid',qos)
    gp = node.create_publisher(PoseStamped,prefix+'/goal',10)
    tp = node.create_publisher(TFMessage,prefix+'/tf',10)
    node.create_subscription(Route,prefix+'/path',results.append,10)
    def spin(duration):
        end = time.monotonic()+duration
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.01)
    def set_pose(p,q,x,y,yaw):
        p.x,p.y = float(x),float(y)
        q.z,q.w = math.sin(yaw/2),math.cos(yaw/2)
    records = []
    with open('global_node.log','w') as log:
        proc = subprocess.Popen([str(args.binary),*opts],stdout=log,stderr=subprocess.STDOUT)
        try:
            for _ in range(100):
                if all(p.get_subscription_count() for p in [mp,gp,tp]):
                    break
                spin(.05)
            else:
                raise RuntimeError('Isolated planner did not connect. Check global_node.log')
            grid.header.stamp = node.get_clock().now().to_msg()
            mp.publish(grid)
            spin(.4)
            for idx,(rx,case) in enumerate(cases,1):
                if not args.static:
                    scene=last(grids,rx)[1]
                    scene.header.stamp=node.get_clock().now().to_msg()
                    mp.publish(scene)
                    spin(.17)
                tr = TransformStamped()
                tr.header.frame_id,tr.child_frame_id = 'map','veh'
                set_pose(tr.transform.translation,tr.transform.rotation,*case[:3])
                for _ in range(3):
                    tr.header.stamp = node.get_clock().now().to_msg()
                    tp.publish(TFMessage(transforms=[tr]))
                    spin(.04)
                goal = PoseStamped()
                goal.header.frame_id = 'map'
                set_pose(goal.pose.position,goal.pose.orientation,*case[3:])
                goal.header.stamp = node.get_clock().now().to_msg()
                results.clear()
                gp.publish(goal)
                spin(.40)
                paths = [m for m in results if m.header.stamp==goal.header.stamp]
                records.append(dict(id=idx, counts=[len(m.poses) for m in paths],
                    xy=[[p.pose.position.x,p.pose.position.y] for p in paths[-1].poses] if paths else []))
                assert paths, (idx, 'missing planner response')
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()
    Path('node_paths.json').write_text(json.dumps(records,indent=2))
    print([item['counts'] for item in records])


if __name__ == '__main__':
    main()
