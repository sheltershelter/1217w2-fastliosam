from pathlib import Path
import hashlib
import os
import sqlite3
import tempfile
import time

import yaml
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT / "example"
BIN = ROOT / "install/fast_lio_sam/lib/fast_lio_sam"
LIDAR, IMU, GNSS = "/rslidar_points_fairy", "/imu/raw_data", "/gnss"
TYPES = {LIDAR:"sensor_msgs/msg/PointCloud2", IMU:"sensor_msgs/msg/Imu",
         GNSS:"sensor_msgs/msg/NavSatFix"}


def require(condition, message):
    if not condition:
        raise SystemExit(message)


def output_dir(mode):
    runs = ROOT / "runs"
    runs.mkdir(exist_ok=True)
    folder = Path(tempfile.mkdtemp(prefix=time.strftime(mode+"-%Y%m%d-%H%M%S-"), dir=runs))
    print("本次输出", folder, flush=True)
    return folder


def link_result(name, path):
    link = ROOT / "runs" / name
    require(not link.exists() or link.is_symlink(), f"{link} 已存在，未覆盖。结果在 {path}")
    tmp = link.with_name("." + name + "-" + str(os.getpid()))
    tmp.symlink_to(os.path.relpath(path, link.parent))
    tmp.replace(link)


def check_fields(m):
    fields = {f.name:f.datatype for f in m.fields}
    expected = dict(x=7, y=7, z=7, intensity=7, ring=4, timestamp=8)
    require(m.width*m.height and all(fields.get(k)==v for k,v in expected.items()),
            "需要 XYZIRT 点云（ring 为 uint16，timestamp 为 float64）。当前字段 "+str(fields))


def inspect_bag(path, need_gnss):
    file = path / "metadata.yaml"
    require(file.is_file(), f"找不到 {file}。请先解压 ROS 2 录包，传入含 metadata.yaml 的目录。")
    meta = yaml.safe_load(file.read_text())["rosbag2_bagfile_information"]
    require(meta["storage_identifier"] == "sqlite3" and not meta.get("compression_format"),
            "当前脚本支持未压缩的 ROS 2 SQLite3 录包。")
    parts = [path / name for name in meta["relative_file_paths"]]
    require(parts and all(p.is_file() for p in parts), "录包缺少 .db3 分卷。")
    topics = {item["topic_metadata"]["name"]:item for item in meta["topics_with_message_count"]}
    for topic in ([LIDAR, IMU, GNSS] if need_gnss else [LIDAR, IMU]):
        item = topics.get(topic)
        require(item and item["topic_metadata"]["type"] == TYPES[topic] and item["message_count"]>0,
                "录包缺少有效话题 "+topic+" "+TYPES[topic])
        print(topic, item["message_count"])
    for db in parts:
        connection = sqlite3.connect(db.as_uri()+"?mode=ro", uri=True)
        try:
            row = connection.execute("SELECT data FROM messages WHERE topic_id IN "
                "(SELECT id FROM topics WHERE name=?) ORDER BY timestamp LIMIT 1", (LIDAR,)).fetchone()
        finally:
            connection.close()
        if row:
            cloud = deserialize_message(row[0], PointCloud2)
            check_fields(cloud)
            return parts, cloud.header.stamp.sec + cloud.header.stamp.nanosec*1e-9
    raise SystemExit("分卷内没有雷达点云。")


def digest(path):
    sha = hashlib.sha256()
    with path.open("rb") as f:
        for data in iter(lambda: f.read(1024*1024), b""):
            sha.update(data)
    return sha.hexdigest()


def georef(folder):
    from math import isfinite
    pcd = folder / "global.pcd"
    info = folder / "georeference.yaml"
    require(pcd.is_file() and info.is_file(),
            f"{folder} 需要 global.pcd 及配套 georeference.yaml。新地图请先运行 calibrate。")
    g = yaml.safe_load(info.read_text())
    require(g.get("map_sha256")==digest(pcd), "标定与地图校验不一致，拒绝加载。请选同一版本。")
    v = g["georeference"]
    require(len(v)==10 and all(isfinite(x) for x in v), "标定参数无效。")
    return [float(x) for x in v]
