"""Read-only GridMap access for the three December 15 navigation bags."""
from pathlib import Path
import os,sys,subprocess,time,sqlite3,csv
import rclpy,numpy as np
from sensor_msgs.msg import PointCloud2
from rclpy.serialization import deserialize_message
from grid_map_msgs.msg import GridMap
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import OccupancyGrid
H=Path(sys.argv[1])
tag=sys.argv[2]
folder=Path("bags/W2_navigation_20261215_"+tag)
W=Path.home()/'.cache/scout-continuous-w2/install'
def ns(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
def messages(topic,typ=PointCloud2):
 for f in sorted(folder.glob('*.db3')):
  db=sqlite3.connect(f.resolve().as_uri()+'?mode=ro',uri=True)
  for blob, in db.execute("select data from messages where topic_id=(select id from topics where name=?) order by timestamp",(topic,)):
   yield deserialize_message(blob,typ)
  db.close()
