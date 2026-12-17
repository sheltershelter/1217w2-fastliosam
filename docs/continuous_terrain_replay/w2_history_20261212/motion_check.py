"""Synthetic grid_cost_map checks appended AFTER the recorded replay, in a separate map area."""
import time

import numpy as np
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage


def cloud(stamp, points):
    msg = PointCloud2()
    msg.header.frame_id = 'veh'
    msg.header.stamp = stamp
    msg.width, msg.height = len(points), 1
    msg.fields = [PointField(name=n, offset=4*i, datatype=7, count=1)
                  for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
    msg.point_step, msg.row_step = 16, 16*len(points)
    msg.data = np.asarray(points, dtype='<f4').tobytes()
    return msg


def verify(start, clock, transforms, publishers, received, wait_until):
    def step(n, hits, ground, points=3, both=False):
        ns = start + n*100000000
        stamp = Time(nanoseconds=ns).to_msg()
        tr = TransformStamped()
        tr.header.stamp, tr.header.frame_id, tr.child_frame_id = stamp, 'map', 'veh'
        tr.transform.rotation.w = 1.
        tr.transform.translation.x = tr.transform.translation.y = 300.
        clock.publish(Clock(clock=stamp))
        transforms.publish(TFMessage(transforms=[tr]))
        ground = [(x+dx, y+dy, -.1225, 10.) for x,y in ground+[(5.25, 2.25)]
                  for dx,dy in ((-.06,0),(0,.06),(.06,-.06))[:points]]
        hits = hits+[(6.15, -2.25, .5, 50.)]
        publishers[0].publish(cloud(stamp,ground))
        publishers[1].publish(cloud(stamp,hits))
        time.sleep(.005)
        publishers[2].publish(cloud(stamp,ground+hits))
        wait_until(lambda: all(ns in queue for queue in received.values()),2)
        grids = {k:np.asarray(q.pop(ns).data).reshape(100,100) for k,q in received.items()}
        return grids if both else grids['motion']

    # New coordinate area, outside the static prior. Do not score the reset frame.
    step(0, [], [])
    series = []
    for n in range(6):
        # Two vertically adjacent grid cells travel across the ground.
        hits = [(2.85+n*.30, y, .5, 50.) for y in (.75,1.05)]
        g = step(1+n,hits,[(2.85,.75)] if n>=3 else [])
        assert g[52,59+n] < 0 or g[52,59+n] > 50
        series.append(int(g[52,59]))
    assert series[:5]==[-1]*5 and 0 <= series[5] <= 50, series
    # A hard return must take precedence over the pending veto.
    sentry = [(2.85,1.05,.40,40.), (2.85,1.05,.12,40.)]
    hard = int(step(7,sentry,[])[53,59])
    assert hard == 100
    # Check a second hit, then the first ground observation after a 16 s gap.
    # Without a pending veto this observed flat cell is immediately low cost.
    weak = int(step(165,[(2.85,1.05,.4,50.)],[])[53,59])
    assert weak < 0 or weak > 50
    static = [int(step(n,[],[(2.85,1.05)])[53,59]) for n in (326,327,328)]
    assert static[:2] == [-1,-1] and 0 <= static[2] <= 50, static
    result = dict(moving_series=series, live_hard=hard, single_return=weak, static_series=static)
    if 'previous' in received:
        # Fresh hit at the same location, then five two-point observations with
        # one missed cell. Absence of returns must not release at the gap.
        step(329,[(2.85,1.05,.4,50.)],[])
        sparse = {k: [] for k in received}
        for n in range(490,496):
            grids = step(n,[],[] if n==493 else [(2.85,1.05)],points=2,both=True)
            for k,a in grids.items():
                sparse[k].append(int(a[53,59]))
        assert sparse['previous'] == [-1]*6, sparse
        assert sparse['motion'][:5] == [-1]*5 and 0 <= sparse['motion'][5] <= 50, sparse
        result['sparse'] = sparse
    return result
