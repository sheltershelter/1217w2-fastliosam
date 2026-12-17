# -*- coding: utf-8 -*-
"""rosbag2 包的读取 / 对拍 / 导出工具。**不依赖 ROS**, 纯 sqlite3。

用法:
    python3 -m deta100_ins.bagtools check <bag_dir>
    python3 -m deta100_ins.bagtools survey <bag_dir>
    python3 -m deta100_ins.bagtools dump <bag_dir> <out.bin>
"""
import glob
import json
import os
import sqlite3
import struct
import sys

from .parser import parse_fdilink_payload, crc8, crc16, FDILINK_MSGS


# --------------------------------------------------------------------------
# CDR 解包
# --------------------------------------------------------------------------
# ROS2 用 CDR 序列化: 前 4 字节是封装头(小端 00 01 00 00), 后面才是消息体。
# 封装头不是长度字段, 误当长度会解出垃圾 —— 下面所有解析都从 offset 4 开始。

def _u32(d, p):
    return int.from_bytes(d[p:p + 4], "little")


def _align(p, a=4):
    return (p + a - 1) // a * a


def parse_cdr_uint8_multiarray(d):
    """std_msgs/UInt8MultiArray 的 CDR 解包。"""
    p = 4
    try:
        ndim = _u32(d, p); p += 4
        for _ in range(ndim):
            p = _align(p); p += 4          # dim_size
            p = _align(p); p += 4          # dim_stride
            p = _align(p); slen = _u32(d, p); p += 4
            p += slen                      # dim_label(含结尾 \0)
        p = _align(p); p += 4              # data_offset
        p = _align(p); cnt = _u32(d, p); p += 4
        if cnt < 0 or p + cnt > len(d):
            return None
        return d[p:p + cnt]
    except Exception:
        return None


def parse_cdr_bytes(d):
    """std_msgs/Bytes(仅 Rolling/Jazzy 有这个类型)"""
    if len(d) < 8:
        return None
    n = _u32(d, 4)
    if 0 <= n <= len(d) - 8:
        return d[8:8 + n]
    return None


def parse_cdr_string(d):
    """std_msgs/String"""
    if len(d) < 8:
        return None
    n = _u32(d, 4)
    if 0 < n <= len(d) - 8:
        return d[8:8 + n].decode("utf-8", "ignore").rstrip("\x00")
    return None


def _hex2bytes(s):
    if not s:
        return None
    try:
        return bytes.fromhex(s.strip())
    except ValueError:
        return None


def extract_bytes_msg(payload, msg_type=""):
    """从 /ins/bytes 消息的 CDR 字节里取出原始帧。

    支持 UInt8MultiArray(默认)、Bytes(新 ROS)、String(十六进制)。
    类型认不出来时挨个试, 并用 FDILink 帧特征(首 0xFC / 末 0xFD)校验结果。
    """
    t = msg_type or ""
    cands = []
    if "UInt8MultiArray" in t:
        cands.append(lambda: parse_cdr_uint8_multiarray(payload))
    if t.endswith("Bytes"):
        cands.append(lambda: parse_cdr_bytes(payload))
    if "String" in t:
        cands.append(lambda: _hex2bytes(parse_cdr_string(payload)))
    cands.append(lambda: parse_cdr_uint8_multiarray(payload))
    cands.append(lambda: parse_cdr_bytes(payload))
    cands.append(lambda: _hex2bytes(parse_cdr_string(payload)))
    for fn in cands:
        try:
            b = fn()
        except Exception:
            b = None
        if b and len(b) >= 8 and b[0] == 0xFC and b[-1] == 0xFD:
            return b
    i = payload.find(b"\xfc")
    j = payload.rfind(b"\xfd")
    if i >= 0 and j > i:
        return payload[i:j + 1]
    return None


def extract_string_msg(payload):
    """std_msgs/String 的 CDR 解包"""
    n = _u32(payload, 4) if len(payload) >= 8 else 0
    if 0 < n <= len(payload) - 8:
        s = payload[8:8 + n].decode("utf-8", "ignore").rstrip("\x00")
        if s.startswith("{"):
            return s
    i = payload.find(b"{")
    j = payload.rfind(b"}")
    if i >= 0 and j > i:
        return payload[i:j + 1].decode("utf-8", "ignore")
    return None


# --------------------------------------------------------------------------
# 读包
# --------------------------------------------------------------------------
def iter_db3(bag_dir):
    """遍历所有 .db3 的消息: (topic_name, topic_type, timestamp_ns, payload)"""
    # 注意: Humble 的 `ros2 bag record -o X` 生成的是 X/X/*.db3, 必须递归找
    dbs = sorted(glob.glob(os.path.join(bag_dir, "**", "*.db3"), recursive=True))
    if not dbs:
        raise SystemExit("没找到 .db3 文件, bag 目录: %s" % bag_dir)
    for db in dbs:
        con = sqlite3.connect(db)
        cur = con.cursor()
        try:
            rows = cur.execute("SELECT id, name, type FROM topics").fetchall()
            tid2name = dict((r[0], r[1]) for r in rows)
            tid2type = dict((r[0], r[2]) for r in rows)
            for ts, tid, data in cur.execute(
                    "SELECT timestamp, topic_id, data FROM messages ORDER BY timestamp"):
                yield tid2name.get(tid, "?"), tid2type.get(tid, ""), ts, data
        except sqlite3.Error as e:
            print("读取 %s 失败: %s" % (db, e))
        finally:
            con.close()


def read_metadata(bag_dir):
    """返回 {topic_name: {"type":..., "count":...}}"""
    meta_path = None
    for cand in ("metadata.yaml", "metadata.yml"):
        p = os.path.join(bag_dir, cand)
        if os.path.exists(p):
            meta_path = p
            break
    if meta_path is None:
        try:
            subs = [d for d in os.listdir(bag_dir)
                    if os.path.isdir(os.path.join(bag_dir, d))]
        except OSError:
            subs = []
        for d in subs:
            for cand in ("metadata.yaml", "metadata.yml"):
                p = os.path.join(bag_dir, d, cand)
                if os.path.exists(p):
                    meta_path = p
                    break
            if meta_path:
                break

    topics = {}
    if not meta_path:
        return topics
    txt = open(meta_path, encoding="utf-8", errors="ignore").read()
    cur = None
    for line in txt.splitlines():
        s = line.strip()
        if s.startswith("- topic_metadata:"):
            cur = {"name": "?", "type": "?"}
            continue
        if s.startswith("- name:"):
            cur = {"name": s.split(":", 1)[1].strip()}
            continue
        if cur is None:
            continue
        if s.startswith("name:"):
            cur["name"] = s.split(":", 1)[1].strip()
        elif s.startswith("type:"):
            cur["type"] = s.split(":", 1)[1].strip()
        elif s.startswith("serialization_format:"):
            cur["serialization_format"] = s.split(":", 1)[1].strip()
        elif s.startswith("message_count:") or s.startswith("messages_count:"):
            try:
                cur["count"] = int(s.split(":", 1)[1].strip())
            except ValueError:
                pass
        if cur.get("name") and cur.get("count") is not None:
            topics[cur["name"]] = cur
            cur = None
    return topics


def decode_fdilink(raw):
    """重新解一帧 FDILink, 返回 (cmd, name, fields) 或 None"""
    if not raw or len(raw) < 8 or raw[0] != 0xFC:
        return None
    cmd, ln = raw[1], raw[2]
    if len(raw) < 7 + ln + 1:
        return None
    payload = raw[7:7 + ln]
    if crc8(raw[0:4]) != raw[4]:
        return None
    if crc16(payload) != ((raw[5] << 8) | raw[6]):
        return None
    if raw[7 + ln] != 0xFD:
        return None
    name, fields = parse_fdilink_payload(cmd, payload, True)
    return cmd, name, fields


def survey_bag(bag_dir):
    """统计包里有哪些 FDILink 报文: {(cmd, len): 条数}, 总帧数"""
    counts = {}
    total = 0
    for tname, ttype, ts, data in iter_db3(bag_dir):
        if tname != "/ins/bytes":
            continue
        b = extract_bytes_msg(data, ttype)
        if not b or len(b) < 8 or b[0] != 0xFC:
            continue
        key = (b[1], b[2])
        counts[key] = counts.get(key, 0) + 1
        total += 1
    return counts, total


def dump_bag(bag_dir, out_path):
    """把包里的 /ins/bytes 导出成连续的原始字节流"""
    n = 0
    with open(out_path, "wb") as f:
        for tname, ttype, ts, data in iter_db3(bag_dir):
            if not tname.endswith("/bytes"):
                continue
            b = extract_bytes_msg(data, ttype)
            if b:
                f.write(b)
                n += 1
    return n


def check_bag(bag_dir, tol=0.2, show=5, verbose=True):
    """对拍: 用 /ins/bytes 重新解码, 和 /ins/raw 比对。返回 (ok, 统计)"""
    topics = read_metadata(bag_dir)
    if verbose:
        print("=== bag 话题 ===")
        for name, info in sorted(topics.items()):
            print("  %-22s %-45s %s 条" % (name, info.get("type", "?"),
                                           info.get("count", "?")))
        if not topics:
            print("  (没读到 metadata.yaml, 继续按 db3 统计)")

    counts = {}
    raw_msgs = []
    byte_msgs = []
    for tname, ttype, ts, data in iter_db3(bag_dir):
        counts[tname] = counts.get(tname, 0) + 1
        if tname.endswith("/raw"):
            s = extract_string_msg(data)
            if s:
                try:
                    raw_msgs.append((ts, json.loads(s)))
                except json.JSONDecodeError:
                    pass
        elif tname.endswith("/bytes"):
            b = extract_bytes_msg(data, ttype)
            if b:
                byte_msgs.append((ts, b))

    if verbose:
        print("\n=== 实际消息数 ===")
        for k in sorted(counts):
            print("  %-22s %d" % (k, counts[k]))

    if not raw_msgs and not byte_msgs:
        print("\n包里没有 /ins/raw 或 /ins/bytes, 无法对拍。")
        return False, {}

    if verbose:
        print("\n=== 对拍: 用 /ins/bytes 重新解码, 和 /ins/raw 比对 ===")
    unmatched = []
    diffs = []
    checked = 0
    renamed = 0
    renamed_fields = 0
    tol_ns = int(tol * 1e9)
    has_cmd = any("cmd" in m[1] for m in raw_msgs)

    for ts_b, raw in byte_msgs:
        dec = decode_fdilink(raw)
        if dec is None:
            unmatched.append((ts_b, "FDILink 校验失败(CRC8/CRC16/帧尾)"))
            continue
        cmd, name, fields = dec
        if has_cmd:
            cand = [m for m in raw_msgs if abs(m[0] - ts_b) <= tol_ns
                    and m[1].get("cmd") == cmd]
        else:
            cand = [m for m in raw_msgs if abs(m[0] - ts_b) <= tol_ns
                    and m[1].get("msg") == name]
        if not cand:
            # 录制时这个包还不被支持(当时叫 CMD_0xNN)
            cand = [m for m in raw_msgs if abs(m[0] - ts_b) <= tol_ns
                    and m[1].get("msg") == "CMD_0x%02X" % cmd]
            if cand:
                renamed += 1
        if not cand:
            unmatched.append((ts_b, "找不到对应的 /ins/raw (%s)" % name))
            continue
        cand.sort(key=lambda m: abs(m[0] - ts_b))
        jd = cand[0][1].get("fields") or {}
        fd = dict((n, v) for n, v, _ in fields)
        bad = []
        for k, v in fd.items():
            if k not in jd:
                # 录制时还没这个字段(字段表后来变了), 不是数据不一致
                renamed_fields += 1
                continue
            a, b = float(v), float(jd[k])
            if abs(a - b) > max(1e-6, abs(b) * 1e-6):
                bad.append("%s: 重解=%.9g 录制=%.9g" % (k, a, b))
        checked += 1
        if bad:
            diffs.append((ts_b, name, bad))
        if verbose and checked <= show:
            print("  [%s] %s  字段 %d 个, 差异 %d 处"
                  % (ts_b, name, len(fd), len(bad)))
            for b in bad[:5]:
                print("      %s" % b)

    if verbose:
        print("\n  对拍帧数: %d   有差异: %d   无法配对: %d"
              % (checked, len(diffs), len(unmatched)))
        if renamed:
            print("  (其中 %d 帧是录制时还不认识的包, 现在已补上字段表)" % renamed)
        if renamed_fields:
            print("  (%d 帧的字段表版本与现在不同(包是旧版录的), 已跳过字段比对)"
                  % renamed_fields)
        for ts, why in unmatched[:5]:
            print("  ! %d %s" % (ts, why))
        if diffs:
            print("  差异样例:")
            for ts, name, bad in diffs[:3]:
                print("   - %d %s: %s" % (ts, name, "; ".join(bad[:3])))

    ok = (not diffs) and (not unmatched) and checked > 0
    if verbose:
        print("\n结论: %s" % ("✅ 包内原始字节与解码值完全一致，可直接用于对拍" if ok
                              else "⚠️  存在差异或未配对，见上面明细"))
    return ok, {"checked": checked, "diffs": len(diffs), "unmatched": len(unmatched)}


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="rosbag2 工具")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("check"); p.add_argument("bag")
    p.add_argument("--tol", type=float, default=0.2)
    p.add_argument("--show", type=int, default=5)
    p = sub.add_parser("survey"); p.add_argument("bag")
    p = sub.add_parser("dump"); p.add_argument("bag"); p.add_argument("out")
    a = ap.parse_args()
    if a.cmd == "check":
        sys.exit(0 if check_bag(a.bag, a.tol, a.show)[0] else 1)
    elif a.cmd == "survey":
        c, t = survey_bag(a.bag)
        print("=== 包内 FDILink 报文统计 (共 %d 帧) ===" % t)
        for (cmd, ln), n in sorted(c.items()):
            spec = FDILINK_MSGS.get(cmd)
            print("  0x%02X   载荷 %d 字节  %d 条  %s"
                  % (cmd, ln, n, spec[0] if spec else "未支持"))
    else:
        print("已导出 %d 帧 -> %s" % (dump_bag(a.bag, a.out), a.out))
