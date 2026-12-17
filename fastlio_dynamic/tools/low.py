"""Experimental near-ground pass. Never modify the original input map."""
import argparse
from pathlib import Path
import subprocess as sp
import sys
import yaml
from common import ROOT, EXAMPLE, georef, link_result, output_dir, require, digest

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("map",type=Path)
parser.add_argument("ground",type=Path)
args=parser.parse_args()
folder=args.map.resolve()
ground=args.ground.resolve()
require(ground.is_file() and (folder/"scans").is_dir() and
        all((folder/n).is_file() for n in ("keyframe_pose.txt","global.pcd","dynamic_candidates.pcd")),
        "需要带 scans、动态候选和关键帧轨迹的建图结果，以及同坐标下的地面 PCD。")
if ground==(EXAMPLE/"ground.pcd").resolve():
    require(digest(folder/"global.pcd")==digest(EXAMPLE/"global.pcd"),
            "示例地面仅供匹配的 1059 完整地图使用。请提供当前地图对应的地面。")
geo=georef(folder) if (folder/"georeference.yaml").is_file() else None
dest=output_dir("low")/"map"
sp.run([sys.executable,ROOT/"tools/filter_low_traces.py",folder,ground,dest],check=True)
if geo is not None:
    (dest/"georeference.yaml").write_text(yaml.safe_dump(dict(
        georeference=geo, map_sha256=digest(dest/"global.pcd"))))
link_result("last_low",dest)
print("试验地图",dest/"global.pcd")
