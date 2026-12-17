"""Offline processing, RViz replay and real-sensor mode with isolated output."""
import argparse
import fcntl
import os
from pathlib import Path
import signal
import subprocess as sp
import sys
import time

import numpy as np
import yaml
from common import (ROOT, EXAMPLE, BIN, LIDAR, IMU, GNSS, require, output_dir,
                    link_result, inspect_bag, georef)


def points(pcd):
    with pcd.open("rb") as f:
        for line in f:
            if line.startswith(b"POINTS "):
                return int(line.split()[1])
            if line.startswith(b"DATA "):
                break
    raise SystemExit("无法解析点数 "+str(pcd))


def stop(p, timeout=8):
    if p is None or p.poll() is not None:
        return
    p.send_signal(signal.SIGINT)
    try:
        p.wait(timeout=timeout)
    except sp.TimeoutExpired:
        p.terminate()
        p.wait(timeout=10)


def run_view(mapper, out, prior, live, bag, folder, trace, rate, show):
    # Never mix recorded /tf, /Odometry, /path etc. into this new estimate.
    rviz = background = player = process = None
    children = []
    def launch(name, cmd):
        with (out / (name+".log")).open("w") as f:
            child = sp.Popen(cmd, stdout=f, stderr=sp.STDOUT, start_new_session=True)
        children.append((name, child))
        return child
    def monitor():
        for name, p in children:
            if p.poll() is not None and p != player:
                raise SystemExit(f"{name} 意外退出，请查看 {out}/{name}.log")
    try:
        if show:
            require(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"),
                    "未发现图形桌面。请用 map / prior，或在实车命令后加 --no-rviz。")
            if prior:
                background = launch("background", [sys.executable, ROOT/"tools/prior_background.py", folder/"global.pcd"])
            rviz = launch("rviz", ["rviz2", "-d", ROOT/"rviz"/("prior.rviz" if prior else "online.rviz"),
                                  "--ros-args", "-p", "use_sim_time:="+str(not live).lower()])
        process = launch("run", mapper)
        if live:
            print("等待传感器。按一次 Ctrl+C 正常结束，建图时请等待导出完成。")
        else:
            # Wait for estimator subscriptions before starting the ROS 2 player.
            import rclpy
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            gate = rclpy.create_node("fastlio_replay_check")
            topics = [LIDAR, IMU]+([GNSS] if prior else [])
            try:
                deadline = time.monotonic()+45
                while not all(any(x.node_name=="fast_lio_sam" for x in gate.get_subscriptions_info_by_topic(t)) for t in topics):
                    monitor()
                    require(time.monotonic()<deadline, "等待点云或 IMU 订阅超时，请检查 run.log。")
                    time.sleep(.2)
                require(not any(gate.count_publishers(t) for t in topics), "本 ROS 域已有传感器发布，请关闭重复回放或更换 FASTLIO_DOMAIN。")
            finally:
                gate.destroy_node()
                rclpy.shutdown()
            time.sleep(2)
            monitor()
            print("回放原始话题", topics, "倍速", rate)
            player = launch("play", ["ros2", "bag", "play", str(bag), "--clock", "100",
                                    "--rate", str(rate), "--topics", *topics])
        seen, notice = False, time.monotonic()+8
        while True:
            if rviz is not None and rviz.poll() == 0:
                print("RViz 已关闭，正在结束本次运行。")
                break
            monitor()
            if not seen and trace.exists() and trace.stat().st_size>100:
                seen = True
                print("已输出地图位姿", trace)
            if not seen and time.monotonic()>notice:
                print("尚未输出位姿，请检查传感器、初始化及日志", out/"run.log")
                notice=time.monotonic()+10
            if player is not None and player.poll() is not None:
                require(player.returncode==0, f"回放失败，请查看 {out}/play.log")
                time.sleep(1.5)
                break
            time.sleep(.25)
    except KeyboardInterrupt:
        print("已请求结束，正在整理数据，请勿重复中断。")
    finally:
        stop(player)
        stop(process, 180)
        stop(rviz)
        stop(background)
    require(process is not None and process.returncode==0, f"程序未正常退出，请检查 {out}/run.log")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["map","prior","view-map","view-prior","live-map","live-prior"])
    parser.add_argument("paths", nargs="*", type=Path)
    parser.add_argument("--rate", type=float, default=0.5, help="RViz 回放倍速")
    parser.add_argument("--no-rviz", action="store_true", help="关闭图形界面")
    args=parser.parse_args()
    prior=args.mode.endswith("prior")
    live=args.mode.startswith("live-")
    offline=args.mode in ("map","prior")
    require(0 < args.rate <= 10, "请指定大于 0 且不大于 10 的回放速度。")
    paths=[p.expanduser().resolve() for p in args.paths]
    require(len(paths)<=int(not live)+int(prior), "多余的路径参数，请查看 bash run.sh help")
    bag=None
    if not live:
        bag=paths.pop(0) if paths else EXAMPLE/"demo"
        inspect_bag(bag, prior)
    folder=paths.pop(0) if paths else EXAMPLE
    if prior:
        geo=georef(folder)
        print("定位地图", folder/"global.pcd")
    if not offline:
        lock=(ROOT/(".session-"+os.environ["ROS_DOMAIN_ID"])).open("a")
        try:
            fcntl.flock(lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit("同一域已运行一个建图或定位进程，请先结束。")
    out=output_dir(args.mode)
    cfg=yaml.safe_load((ROOT/"config/fairy_slam.yaml").read_text())
    p=cfg["/**"]["ros__parameters"]
    p.update({"common/mode":2 if prior else 1, "offline/input_mode":"offline" if offline else "online",
              "offline/bag_path":str(bag) if bag else "", "sam_enable":not prior,
              "prior_map/prior_init":prior, "prior_map/gnss_seed":prior,
              "lio_sam/keyframe_export_en":not prior, "lio_sam/keyframe_global_pcd_en":not prior,
              "lio_sam/filter_dynamic":not prior, "publish/online_tree_pub_en":not offline and not prior,
              "publish/scan_publish_en":not offline})
    if prior:
        from common import digest
        cache=ROOT/"runs"/"trees"
        cache.mkdir(exist_ok=True)
        tree=cache/(digest(folder/"global.pcd")+"-"+digest(BIN/"pcd_to_ikdtree_bin")[:12]+".bin")
        if not tree.is_file() or tree.stat().st_size==0:
            tmp=out/"prior.bin"
            sp.run([BIN/"pcd_to_ikdtree_bin", folder/"global.pcd", tmp], check=True)
            require(tmp.stat().st_size>0,"生成地图索引失败。")
            tmp.replace(tree)
        p["prior_map/prior_tree_path"]=str(tree)
        p["prior_map/georeference"]=geo
    (out/"params.yaml").write_text(yaml.safe_dump(cfg))
    trace=out/"trajectory_map.csv"
    os.environ.update(FASTLIO_OUTPUT_DIR=str(out), FASTLIO_MAP_TRACE=str(trace))
    mapper=[BIN/"fastlio_mapping","--ros-args","--params-file",out/"params.yaml"]
    if offline:
        print("正在处理录包，日志",out/"run.log")
        with (out/"run.log").open("w") as log:
            result=sp.run(mapper, stdout=log, stderr=sp.STDOUT)
        require(result.returncode==0,f"运行失败，请查看 {out}/run.log")
    else:
        run_view(mapper,out,prior,live,bag,folder,trace,args.rate,not args.no_rviz)
    content=(out/"run.log").read_text(errors="replace")
    for line in content.splitlines():
        if any(key in line for key in ("Dynamic filter:", "GNSS prior seed", "loaded prior ikdtree")):
            print(line)
    require(trace.is_file() and trace.stat().st_size>100, f"没有生成有效位姿，检查输入话题、GNSS 和地图范围。日志 {out}/run.log")
    poses=np.loadtxt(trace, delimiter=",", skiprows=1, ndmin=2)
    require(np.isfinite(poses).all() and poses.shape[1]==8, "轨迹包含无效位姿。")
    print("地图位姿",len(poses),"帧，覆盖 %.2f 秒"%(poses[-1,0]-poses[0,0]),trace)
    if prior:
        require("GNSS prior seed" in content, "未确认 GNSS 初始化，请检查 run.log。")
        link_result("last_prior",out)
    else:
        target=out/"RESULTS/KEY_FRAMES"
        require((target/"global.pcd").is_file() and "Dynamic filter:" in content,
                f"建图未完整导出，请检查 {out}/run.log")
        removed=target/"dynamic_candidates.pcd"
        n=points(target/"global.pcd")
        require(n>0 and n+(points(removed) if removed.exists() else 0)==points(target/"unfiltered.pcd"),
                "点数校验不通过。")
        link_result("last_map",target)
        print("动态滤除后地图",target/"global.pcd","\n快捷入口",ROOT/"runs/last_map/global.pcd")

if __name__=="__main__":
    main()
