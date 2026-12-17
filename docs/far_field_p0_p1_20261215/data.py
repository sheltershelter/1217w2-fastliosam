from pathlib import Path
import sqlite3,numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
root=Path(__file__).resolve().parents[2]
bags={k:next((root/'bags').glob('*_'+k)) for k in ['141441','141201','1059','1118','140122']}
bags['1608']=Path.home()/'bags_tmp/w2_align_20261211_1608'
allp='/all_lidars_preprocessed_ros'
ground=allp.replace('_ros','_ground_ros')
obs=allp.replace('_ros','_without_ground_ros')
raw='/rslidar_points_fairy'
grid='/grid_cost_map/global_occupancy_grid_map'
local=grid.replace('global','local')
path='/global_planning/path'
def stamp(m):
 t=m.header.stamp
 return t.sec*10**9+t.nanosec
def read(k,*topics):
 for file in sorted(bags[k].glob('*.db3')):
  db=sqlite3.connect(file.as_uri()+'?mode=ro',uri=True)
  kinds={i:(n,get_message(t)) for i,n,t in db.execute('select id,name,type from topics') if n in topics}
  for rx,i,b in db.execute('select timestamp,topic_id,data from messages where topic_id in ('+','.join(map(str,kinds))+') order by timestamp'):
   n,t=kinds[i]
   yield rx,n,deserialize_message(b,t)
  db.close()
def points(m):
 assert m.header.frame_id=='veh' and [f.offset for f in m.fields[:3]]==[0,4,8]
 return np.ndarray((m.width*m.height,3),'<f4',m.data,strides=(m.point_step,4)).copy()
