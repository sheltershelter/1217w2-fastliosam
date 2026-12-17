"""Use the actual install-form W2 binary in localhost fixtures with recorded /tf_static."""
import os,sys,subprocess,shutil
from pathlib import Path

root=Path(__file__).resolve().parent.parent
tmp=Path(sys.argv[1]).resolve()
prefix=Path(sys.argv[2]).resolve()
scenario=sys.argv[3]
binary=prefix/'grid_cost_map/lib/grid_cost_map/build_cost_map'
cfg=prefix/'common/share/common/config/scout_mini_continuous_trial.yaml'
env=dict(os.environ,ROS_LOCALHOST_ONLY='1',PYTHONDONTWRITEBYTECODE='1',
         ROS_LOG_DIR=str(tmp/'log'),PYTHONPATH=str(root/'w2_startup_memory_20261214')+':'+os.environ['PYTHONPATH'])
def run(code,args,domain):
    path=tmp/(scenario+'.py')
    path.write_text(code)
    subprocess.run([sys.executable,str(path),*args],env=dict(env,ROS_DOMAIN_ID=str(domain)),check=True)
if scenario in ['primary','fault','missing_tf','no_lidar_tf','control']:
    src=(root/'w2_startup_memory_20261214/map_ab.py').read_text()
    src=src.replace("variants=['installed','source','gated']", "variants=['gated']")
    src=src.replace("cfg=(Path(str(folder)+'_context')/'navigation_params.yaml').read_text()",f"cfg=Path({str(cfg)!r}).read_text()")
    src=src.replace("if k=='gated':cmd+=['-p','gate_startup_history:=true']",f"cmd[0]={str(binary)!r}")
    src=src.replace(" assert np.array_equal(arr[:,1]>=99,arr[:,2]>=99)",'')
    src=src.replace("  cp.publish(m)", "  before=time.monotonic()\n  cp.publish(m)")
    src=src.replace("  stamps.append(st)", "  stamps.append(st)\n  print('latency',i,time.monotonic()-before)")
    if scenario=='control':
        src=src.replace("  cmd[0]=", "  cmd+=['-p','enable_rear_history_review:=false']\n  cmd[0]=")
        src=src.replace("=='191'","=='193'")
    if scenario=='missing_tf':
        src=src.replace(' ts.publish(TFMessage(transforms=', ' if False:ts.publish(TFMessage(transforms=')
    if scenario=='no_lidar_tf':
        src=src.replace(' for t in msg.transforms]))',' for t in msg.transforms if t.child_frame_id!="rslidar_link"]))')
        src=src.replace("=='191'", "=='192'")
    run(src,[str(tmp)]+(['--empty-ground'] if scenario=='fault' else []),{'no_lidar_tf':192,'control':193}.get(scenario,191))
else:
    assert scenario=='secondary'
    prev=root/'w2_history_20261212/replay.py'
    src=prev.read_text().replace('HERE = Path(__file__).resolve().parent','HERE = Path('+repr(str(prev.parent))+')')
    src=src.replace("(ROOT/'src/common/config/scout_mini_continuous_trial.yaml').read_text()",f"Path({str(cfg)!r}).read_text()")
    src=src.replace('            remap = {t:t',"""            if name=='previous':cmd.extend(['-p','enable_rear_history_review:=false'])
            remap = {t:t""")
    src=src.replace('    ready, received =',"""    latched=node.create_publisher(TFMessage,prefix+'/tf_static',
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    ready, received =""")
    src=src.replace('        mp.publish(global_cloud())',"""        latched.publish(TFMessage(transforms=[t for _,m in bag.read('/tf_static') for t in m.transforms]))
        mp.publish(global_cloud())""")
    src=src.replace('        frames=[]','        frames=[]; snapshots=[]; stamps=[]')
    src=src.replace('            diff=new!=old','''            assert np.array_equal(new,old)
            snapshots.append(new.astype(np.int8))
            stamps.append(st)
            diff=new!=old''')
    src=src[:src.index('            from motion_check import verify')]+"""            np.savez(args.out/'grids.npz', t=stamps, maps=snapshots)
""" + src[src.index("        print(json.dumps(report['summary']"):]
    bag=Path.home()/'bags_tmp/w2_align_20261211_1608/w2_align_20261211_1608_0.db3'
    run(src,[binary,bag,tmp/'old','--previous-motion',binary,'--full-history'],196)
