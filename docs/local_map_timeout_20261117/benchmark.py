"""Profile a temporary copy of production preprocessing on real recorded scans.

Does not edit/rebuild/install the production node or run hardware drivers.
"""
import csv
import hashlib
import json
import os
from pathlib import Path
import shlex
import sqlite3
import subprocess

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

ROOT=Path('/home/shelter/ros2_ws')
OUT=Path(__file__).resolve().parent
TEMP=Path('/tmp/local_map_timeout_bench')
TEMP.mkdir(exist_ok=True)
bag=ROOT/'bags/navigation_20261117_134701'
records=[]
for db in sorted(bag.glob('*.db3')):
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro',uri=True) as c:
        records.extend((db,i) for i, in c.execute(
            "SELECT id FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name='/rslidar_points_fairy') ORDER BY timestamp"))
for frame,index in enumerate(np.linspace(15,len(records)-15,12,dtype=int)):
    db,message_id=records[index]
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro',uri=True) as c:
        data=c.execute('SELECT data FROM messages WHERE id=?',(message_id,)).fetchone()[0]
    msg=deserialize_message(data,PointCloud2)
    fields={f.name:f.offset for f in msg.fields}
    dtype=np.dtype({'names':['x','y','z','intensity'], 'formats':['<f4']*4,
                    'offsets':[fields[n] for n in ['x','y','z','intensity']], 'itemsize':msg.point_step})
    points=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,
                      strides=(msg.row_step,msg.point_step)).reshape(-1)
    np.column_stack([points[n] for n in ['x','y','z','intensity']]).astype('<f4').tofile(TEMP/f'frame_{frame}.bin')

build=ROOT/'build/lidar_preprocess'
flags={}
for line in (build/'CMakeFiles/lidar_preprocess.dir/flags.make').read_text().splitlines():
    if line.startswith('CXX_') and ' = ' in line:
        k,v=line.split(' = ',1);flags[k]=shlex.split(v)
opts=flags['CXX_DEFINES']+flags['CXX_INCLUDES']+flags['CXX_FLAGS']+['-std=c++17']
for source_file,obj in [(OUT/'bench.cpp',TEMP/'bench.o'),
                        (ROOT/'src/slam/lidar_preprocess/src/preprocess_core.cpp',TEMP/'profiled_core.o')]:
    compiled=subprocess.run(['/usr/bin/c++',*opts,'-c',str(source_file),'-o',str(obj)],capture_output=True,text=True)
    if compiled.returncode:
        print(compiled.stderr[-6000:])
        raise RuntimeError(f'Benchmark compilation failed: {source_file}')
link=shlex.split((build/'CMakeFiles/lidar_preprocess.dir/link.txt').read_text())
link=[str(TEMP/'bench.o') if x.endswith('node/preprocess_node.cpp.o') else
      str(TEMP/'profiled_core.o') if x.endswith('src/preprocess_core.cpp.o') else x for x in link]
link[link.index('-o')+1]=str(TEMP/'bench')
subprocess.run(link,cwd=build,check=True,capture_output=True)
keys=['input_points','obstacle_points','ground_points','grid_split_ms','obstacle_ror_ms','ground_ror_ms','voxel_ms','total_ms']
summary={'frames':12,'repeats':3,'isolated_domain':97,
         'notes':'Offline benchmark; not concurrent live navigation performance.'}
for mode in ('serial','parallel'):
    env=dict(os.environ,ROS_DOMAIN_ID='97',ROS_LOCALHOST_ONLY='1',FILTER_MODE=mode)
    result=subprocess.run([str(TEMP/'bench'),'--ros-args','-p',
        'staticyaml_dir:='+str(ROOT/'src/slam/lidar_preprocess/config/static_params.yaml'),
        '-p','parallel_filters:='+str(mode=='parallel').lower()],
        env=env,check=True,capture_output=True,text=True,timeout=45)
    (OUT/(mode+'.log')).write_text(result.stdout+result.stderr)
    rows=[list(map(float,line.split(',')[1:])) for line in result.stdout.splitlines() if line.startswith('PROFILE,')]
    assert len(rows)==36,len(rows)
    with (OUT/(mode+'.csv')).open('w') as f:
        writer=csv.writer(f);writer.writerow(keys);writer.writerows(rows)
    a=np.array(rows)
    summary[mode]={'profiled_calls':len(rows),
         'milliseconds':{key:{'median':float(np.median(a[:,i])), 'p95':float(np.quantile(a[:,i],.95)),
                             'max':float(max(a[:,i]))} for i,key in enumerate(keys) if key.endswith('_ms')}}
hashes=[]
for frame in range(12):
    for part in range(3):
        a=(TEMP/f'serial_{frame}_{part}.out').read_bytes()
        b=(TEMP/f'parallel_{frame}_{part}.out').read_bytes()
        assert a==b,(frame,part)
        hashes.append({'frame':frame,'part':part,'sha256':hashlib.sha256(a).hexdigest()})
summary['all_36_output_clouds_byte_identical']=True
summary['total_time_reduction_fraction']=1-summary['parallel']['milliseconds']['total_ms']['median']/summary['serial']['milliseconds']['total_ms']['median']
(OUT/'output_hashes.json').write_text(json.dumps(hashes,indent=2)+'\n')
(OUT/'benchmark_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2))
