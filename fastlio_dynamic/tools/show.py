"""Display a static exported point cloud without running the estimator."""
import argparse
import os
from pathlib import Path
import signal
import subprocess as sp
import sys
import time
from common import ROOT, EXAMPLE, require

parser=argparse.ArgumentParser()
parser.add_argument("file", type=Path, nargs="?", default=EXAMPLE/"global.pcd")
pcd=parser.parse_args().file.resolve()
if pcd.is_dir():
    pcd=pcd/"global.pcd"
require(pcd.is_file(),f"找不到 PCD 文件 {pcd}")
require(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"),"需要图形桌面。")
print("仅显示点云",pcd,flush=True)
pub=sp.Popen([sys.executable,ROOT/"tools/prior_background.py",pcd,"1"],start_new_session=True)
rviz=None
try:
    rviz=sp.Popen(["rviz2","-d",ROOT/"rviz/map.rviz"],start_new_session=True)
    while rviz.poll() is None:
        require(pub.poll() is None,"地图未能加载。")
        time.sleep(.5)
    require(rviz.returncode==0,"RViz 启动失败，请检查显卡和图形环境。")
except KeyboardInterrupt:
    pass
finally:
    for p in (pub,rviz):
        if p and p.poll() is None:
            p.send_signal(signal.SIGINT)
            try:
                p.wait(timeout=6)
            except sp.TimeoutExpired:
                p.terminate()
                p.wait()
