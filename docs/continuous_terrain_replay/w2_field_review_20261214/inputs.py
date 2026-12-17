from pathlib import Path
import sys,sqlite3,math
import numpy as np
from nav_msgs.msg import OccupancyGrid
from rclpy.serialization import deserialize_message
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'w2_141441_20261214'))
from analyze import read,ts,yaw,wrap,fmt,subset,last
BAG=ROOT/'bags/W2_navigation_20261214_141441'
CONFIG=BAG.with_name(BAG.name+'_context')/'navigation_params.yaml'

def get_grid():
    for file in sorted(BAG.glob('*.db3')):
        db=sqlite3.connect(file.as_uri()+'?mode=ro',uri=True)
        rows=db.execute("select data from messages where topic_id=(select id from topics where name='/grid_cost_map/global_occupancy_grid_map') order by timestamp limit 1").fetchone()
        db.close()
        if rows:
            return deserialize_message(rows[0],OccupancyGrid)
    raise ValueError('no map')

def cases(d):
    tf=[(t,tr) for t,m in d['/tf'] for tr in m.transforms if tr.header.frame_id=='odom' and tr.child_frame_id=='veh']
    assert any(v.header.frame_id=='map' and v.child_frame_id=='odom' and v.transform.rotation.w==1 and v.transform.translation.x==v.transform.translation.y==0 for _,m in d['/tf_static'] for v in m.transforms)
    for rx,g in d['/move_base_simple/goal']:
        t,path=next((time,p) for time,p in d['/global_planning/path'] if p.header.stamp==g.header.stamp and p.poses)
        xy=np.array([[p.pose.position.x,p.pose.position.y] for p in path.poses])
        tr=next(tr for tm,tr in reversed(tf) if tm<=t and math.hypot(tr.transform.translation.x-xy[0,0],tr.transform.translation.y-xy[0,1])<1e-6)
        yield rx,t,xy,(tr.transform.translation.x,tr.transform.translation.y,yaw(tr.transform.rotation),g.pose.position.x,g.pose.position.y,yaw(g.pose.orientation)),g

def maps():
    seq=[]
    for file in sorted(BAG.glob('*.db3')):
        db=sqlite3.connect(file.as_uri()+'?mode=ro',uri=True)
        for t,blob in db.execute("select timestamp,data from messages where topic_id=(select id from topics where name='/processed_map') order by timestamp"):
            seq.append((t/1e9,deserialize_message(blob,OccupancyGrid)))
        db.close()
    return sorted(seq)

def normal_maps(stamps):
    from grid_map_msgs.msg import GridMap
    layers=['terrain_normal_'+a for a in 'xyz']+['terrain_observation_count','elevation_low','elevation_high','traversability']
    result={}
    for file in sorted(BAG.glob('*.db3')):
        db=sqlite3.connect(file.as_uri()+'?mode=ro',uri=True)
        for blob, in db.execute("select data from messages where topic_id=(select id from topics where name='/grid_cost_map/local_grid_map')"):
            m=deserialize_message(blob,GridMap)
            if ts(m.header.stamp) not in stamps:continue
            assert m.outer_start_index==m.inner_start_index==0 and m.header.frame_id=='veh'
            assert m.data[0].layout.dim[0].label=='column_index'
            result[ts(m.header.stamp)]=np.array([m.data[m.layers.index(name)].data for name in layers]).reshape(-1,100,100)[:,::-1,::-1].copy()
        db.close()
    return result
