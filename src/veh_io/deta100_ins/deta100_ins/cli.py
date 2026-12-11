# -*- coding: utf-8 -*-
"""命令行入口。

    ros2 run deta100_ins node      # 只起节点
    ros2 run deta100_ins record    # 起节点 + 录包 + 自检
    ros2 run deta100_ins raw       # 终端直接打印解出来的数据(排查用)
    ros2 run deta100_ins check <bag_dir>
    ros2 run deta100_ins dump <bag_dir> <out.bin>
    ros2 run deta100_ins survey <bag_dir>
    ros2 run deta100_ins selftest
"""
import argparse
import glob
import os
import signal
import subprocess
import sys
import threading
import time

from .bagtools import check_bag, dump_bag, survey_bag
from .gcan import GcanClient, FrameSource
from .parser import FDILINK_MSGS, decode_filter_status, decode_system_status


# --------------------------------------------------------------------------
def cmd_node(args=None):
    # rclpy parses ROS arguments (including those added by launch_ros).
    # The CLI parser does not understand --ros-args or --params-file.
    from .node import main as node_main
    return node_main()


def cmd_raw(args=None):
    if args is None:
        args = _parse_for("raw")
    """不发布 ROS 话题, 直接在终端打印解出来的数据"""
    client = GcanClient(args.host, args.port, transport=args.transport,
                        logger=lambda m: print(m, file=sys.stderr))
    src = FrameSource(args.mode, args.endian)
    deadline = time.time() + args.seconds
    n = 0
    for unit in client.units(deadline=deadline):
        for name, fields, raw in src.feed_unit(unit):
            n += 1
            print("[%s] %s" % (time.strftime("%H:%M:%S"), name))
            print("   " + "  ".join("%s=%.6g%s" % (k, v, (" " + u) if u else "")
                                   for k, v, u in fields))
            fd = dict((k, v) for k, v, _ in fields)
            if "SYSTEM_STATUS" in fd and "FILTER_STATUS" in fd:
                print("   系统状态: %s" % " / ".join(decode_system_status(fd["SYSTEM_STATUS"])))
                fs = decode_filter_status(fd["FILTER_STATUS"])
                print("   滤波器: %s | GNSS: %s"
                      % (" / ".join("%s=%s" % (k, "是" if v else "否")
                                    for k, v in fs.items() if isinstance(v, bool)),
                         fs["GNSS定位状态"]))
    if n == 0:
        print("\n没收到任何数据帧。排查顺序:", file=sys.stderr)
        if args.transport == "udp":
            print("  1) 核对网关来源 %s 和发往本机的 UDP 目标端口 %d"
                  % (args.host, args.port), file=sys.stderr)
        else:
            print("  1) 端口通不通: nc -vz %s %d" % (args.host, args.port), file=sys.stderr)
        print("  2) 波特率是否两边一致(惯导 1M / 网关 1M)", file=sys.stderr)
        print("  3) 惯导上位机 COM3 是不是 NAV 模式, 有没有开 MSGOUT", file=sys.stderr)
        return 1
    print("\n共收到 %d 帧" % n)
    return 0


def cmd_check(args=None):
    if args is None:
        args = _parse_for("check")
    ok, _ = check_bag(args.bag, tol=args.tol, show=args.show)
    return 0 if ok else 1


def cmd_dump(args=None):
    if args is None:
        args = _parse_for("dump")
    n = dump_bag(args.bag, args.out)
    if n == 0:
        print("包里没找到 /ins/bytes 消息")
        return 1
    print("已导出 %d 帧 -> %s" % (n, args.out))
    return 0


def cmd_survey(args=None):
    if args is None:
        args = _parse_for("survey")
    counts, total = survey_bag(args.bag)
    if not counts:
        print("包里没有 /ins/bytes, 或者一帧都没解出来")
        return 1
    print("=== 包内 FDILink 报文统计 (共 %d 帧) ===" % total)
    print("  %-6s %-12s %-8s %s" % ("包ID", "载荷长度", "条数", "名称"))
    for (cmd, ln), n in sorted(counts.items()):
        spec = FDILINK_MSGS.get(cmd)
        if spec:
            note = "%s (%d 字段)" % (spec[0], len(spec[1]))
        else:
            note = "未支持 -> 原始字节仍在包里, 你的解析代码照样能解"
        print("  0x%02X   %-12d %-8d %s" % (cmd, ln, n, note))
    return 0


def cmd_selftest(args=None):
    if args is None:
        args = _parse_for("selftest")
    from .parser import selftest
    selftest()

    # ---------- 用例 3: 本机 ros2 bag record 的时长参数 ----------
    # 这一条决定"录包怎么停", 跟你装的是哪个 ROS2 版本有关
    print("\n=== 用例3: 本机 ros2 bag record 的时长参数 ===")
    dur = ros2_bag_duration_arg(10)
    if dur:
        print("检测到 --duration  ->  录制时用 %s, 录满自动停" % " ".join(dur))
    else:
        print("没有 --duration (Humble 特征)  ->  录制时不用 -d, "
              "录满 N 秒后自动发 SIGINT 让 rosbag2 优雅收尾")
        print("提醒: Humble 的 -d 是 --max-bag-duration(分卷时长), 传了会一直录下去!")
    return 0


# --------------------------------------------------------------------------
def ros2_bag_duration_arg(seconds):
    """返回录包时长参数, 或者 None(表示这个版本不支持用参数控制时长)。

    版本差异(踩过的坑):
      Humble:  -d = --max-bag-duration  收 **整数秒**,  传 "10.0" 会报
               "invalid int value: '10.0'" 直接退出
      Jazzy+:  -d = --duration           收浮点秒
    所以这里按 --help 的实际内容决定传什么。
    """
    try:
        r = subprocess.run(["ros2", "bag", "record", "--help"],
                           capture_output=True, timeout=25)
        out = ((r.stdout or b"") + (r.stderr or b"")).decode("utf-8", "ignore")
    except Exception:
        return None
    # 坑: Humble 的 -d 是 --max-bag-duration = **分卷时长**(每隔 N 秒切一个文件),
    #      录包会一直录下去, 不是"录 N 秒就停"! 新版才有 --duration(录完就停)。
    #      所以只有真的存在 --duration 时才用 -d, 否则走 SIGINT 收尾。
    #      (--max-bag-duration 里不含 "--duration" 子串, 所以这么判断不会误判)
    import re
    for line in out.splitlines():
        if re.search(r"(?<![\w-])--duration(?![\w-])", line):
            return ["-d", str(float(seconds))]        # 新版: 浮点秒, 录完自己停
    return None


def run_bag_record(cmd, seconds, use_duration):
    """跑 ros2 bag record。

    use_duration=True  -> 靠 -d 自己结束(有 -d 参数时)
    use_duration=False -> 靠我们发 SIGINT(Ctrl+C)结束, rosbag2 会优雅收尾
    """
    p = None
    try:
        p = subprocess.Popen(cmd, start_new_session=True)
    except OSError as e:
        print("ros2 命令跑不起来: %s" % e, file=sys.stderr)
        return -1
    t0 = time.time()
    try:
        while True:
            try:
                return p.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                el = time.time() - t0
                if (not use_duration and el >= seconds) or el > seconds + 10:
                    print("  正在结束 ros2 bag record ...", file=sys.stderr)
                    kill_process_group(p, signal.SIGINT)
                    try:
                        return p.wait(timeout=15)
                    except subprocess.TimeoutExpired:
                        kill_process_group(p, signal.SIGKILL)
                        return -1
                if int(el) % 3 == 0:
                    left = max(0.0, seconds - el)
                    print("  录制中... 剩 %.0f 秒" % left)
    except KeyboardInterrupt:
        # 用户自己按了 Ctrl+C: 一样优雅收尾
        print("  收到 Ctrl+C, 正在结束 ros2 bag record ...", file=sys.stderr)
        kill_process_group(p, signal.SIGINT)
        try:
            return p.wait(timeout=15)
        except subprocess.TimeoutExpired:
            kill_process_group(p, signal.SIGKILL)
            return -1


def kill_process_group(p, sig):
    try:
        os.killpg(os.getpgid(p.pid), sig)
    except Exception:
        try:
            p.kill()
        except Exception:
            pass


def cmd_record(args=None):
    if args is None:
        args = _parse_for("record")
    """起节点 + 用 `ros2 bag record` 录包 + 自检"""
    import rclpy
    from .node import Deta100InsNode

    rclpy.init()
    node = Deta100InsNode(overrides={"host": args.host, "port": args.port,
                                     "mode": args.mode, "endian": args.endian,
                                     "transport": args.transport})
    out = args.out or os.path.join(os.path.expanduser("~"),
                                   "ins_bag_" + time.strftime("%Y%m%d_%H%M%S"))
    prefix = node.get_parameter("topic_prefix").value.rstrip("/")
    topics = [prefix + t for t in ("/imu", "/odometry", "/pose", "/raw", "/bytes")]
    avail = [t for t, p in (("/ins/imu", node.pub_imu),
                            ("/ins/odometry", node.pub_odom),
                            ("/ins/pose", node.pub_pose),
                            ("/ins/raw", node.pub_raw),
                            ("/ins/bytes", node.pub_bytes)) if p is not None]
    topics = [t.replace("/ins", prefix) for t in avail]

    # --only: 只录一个话题(/ins/raw 和 /ins/bytes 才是对拍要用的)
    only = getattr(args, "only", "all")
    if only and only != "all":
        want = prefix + "/" + only.replace("/ins/", "").lstrip("/")
        if want in topics:
            topics = [want]
        else:
            print("话题 %s 不可用, 改为录全部: %s" % (want, " ".join(topics)))

    print("节点已启动: %s host=%s port=%d" % (node.transport, node.host, node.port))
    print("录制话题: %s" % " ".join(topics))
    print("输出目录: %s" % out)

    if os.path.isdir(out):
        import shutil
        shutil.rmtree(out)

    dur = ros2_bag_duration_arg(args.seconds)
    if getattr(args, "duration_flag", False) and not dur:
        print("  (--duration-flag: 本机 ros2 没有 --duration, 忽略, 改用 SIGINT 收尾)",
              file=sys.stderr)
    base = ["ros2", "bag", "record", "-o", out, "-s", args.storage]
    cmd = base + (dur or []) + topics
    if dur:
        print("\n执行: %s   (新版 --duration, 录完自己停)" % " ".join(cmd))
    else:
        print("\n执行: %s" % " ".join(cmd))
        print("  (本版本没有 --duration, 录满 %d 秒后自动发 SIGINT 优雅收尾)" % args.seconds)
    try:
        rc = run_bag_record(cmd, args.seconds, use_duration=bool(dur))
        print("ros2 bag record 退出码: %s" % rc)

        # 没产出包 -> 换一种方式再试一次(不带 -d, 靠 SIGINT 收尾)
        if not (os.path.isdir(out) and glob.glob(os.path.join(out, "**", "*.db3"),
                                                 recursive=True)):
            print("!! 没产出包, 改用 SIGINT 方式重试", file=sys.stderr)
            cmd = base + topics
            print("\n执行: %s" % " ".join(cmd))
            rc = run_bag_record(cmd, args.seconds, use_duration=False)
            print("ros2 bag record 退出码: %s" % rc)
    except KeyboardInterrupt:
        print("\n已中断", file=sys.stderr)
    finally:
        # 顺序很重要: 先停读帧线程 -> 再销毁节点 -> 最后关 context
        # (反过来的话, 线程还在 publish, 会刷一屏 "publisher's context is invalid")
        node.stop()
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass

    if not (os.path.isdir(out) and glob.glob(os.path.join(out, "**", "*.db3"),
                                             recursive=True)):
        print("!! 没产出包目录", file=sys.stderr)
        return 1
    print("\n=== 包信息 ===")
    try:
        subprocess.call(["ros2", "bag", "info", out])
    except OSError as e:
        print("(ros2 不可用: %s)" % e)
    print("\n=== 一致性自检 ===")
    ok, _ = check_bag(out, tol=0.2, show=5)
    print("\n包目录: %s" % out)
    print("回放: ros2 bag play %s" % out)
    return 0 if ok else 1


# --------------------------------------------------------------------------
def _parse_for(cmd_name):
    """按子命令解析命令行(给独立入口点用)"""
    return build_parser().parse_args([cmd_name] + sys.argv[1:])


def build_parser():
    ap = argparse.ArgumentParser(description="DETA100 惯导 ROS2 工具")
    sub = ap.add_subparsers(dest="cmd", required=True)

    def add_conn(p):
        p.add_argument("--host", default="192.168.1.10", help="GCAN-212 网关 IP")
        p.add_argument("--port", type=int, default=8001,
                       help="远端 TCP 数据端口或本机 UDP 监听端口 (默认 UDP: 8001)")
        p.add_argument("--transport", choices=["tcp", "udp"], default="udp")
        p.add_argument("--mode", choices=["fdilink", "fdi_can", "auto"], default="fdilink")
        p.add_argument("--endian", choices=["little", "big"], default="little")

    p = sub.add_parser("node", help="只起 ROS2 采集节点")
    p.set_defaults(func=cmd_node)

    p = sub.add_parser("record", help="录 ROS2 包并自检")
    add_conn(p)
    p.add_argument("--seconds", type=float, default=10)
    p.add_argument("--out", help="包输出目录")
    p.add_argument("--storage", default="sqlite3", help="ros2 bag record 存储插件")
    p.add_argument("--duration-flag", action="store_true",
                   help="强制用 ros2 bag record --duration(本机不支持时自动忽略)")
    p.add_argument("--only", default="all",
                   help="只录一个话题: bytes / raw / imu / odometry / pose (默认 all)")
    p.set_defaults(func=cmd_record)

    p = sub.add_parser("raw", help="终端直接打印解出来的数据")
    add_conn(p)
    p.add_argument("--seconds", type=float, default=10)
    p.set_defaults(func=cmd_raw)

    p = sub.add_parser("check", help="自检/对拍一个包")
    p.add_argument("bag")
    p.add_argument("--tol", type=float, default=0.2)
    p.add_argument("--show", type=int, default=5)
    p.set_defaults(func=cmd_check)

    p = sub.add_parser("dump", help="导出包里的原始字节流")
    p.add_argument("bag")
    p.add_argument("out")
    p.set_defaults(func=cmd_dump)

    p = sub.add_parser("survey", help="扫一个包, 列出里面有哪些报文")
    p.add_argument("bag")
    p.set_defaults(func=cmd_survey)

    p = sub.add_parser("selftest", help="解析逻辑自检")
    p.set_defaults(func=cmd_selftest)

    return ap


def main(argv=None):
    args = build_parser().parse_args(argv)
    return args.func(args)


# --------------------------------------------------------------------------
# 独立入口点(ros2 run deta100_ins deta100_ins_raw --host ...)
# console_scripts 不会传参, 所以这里自己补上子命令再解析
# --------------------------------------------------------------------------
def entry_node():
    return cmd_node()


def entry_record():
    return cmd_record()


def entry_raw():
    return cmd_raw()


def entry_check():
    return cmd_check()


def entry_dump():
    return cmd_dump()


def entry_survey():
    return cmd_survey()


def entry_selftest():
    return cmd_selftest()


if __name__ == "__main__":
    sys.exit(main())
