# -*- coding: utf-8 -*-
"""通过 TCP 或 UDP 接收 GCAN-212 网关的 CAN 数据，并还原 FDILink 帧。

GCAN-212 每个 CAN 帧在以太网上是 **13 字节**:
    字节 0      : 帧信息(低 4 位 = DLC, >8 表示心跳/状态帧)
    字节 1..4   : CAN ID (大端)
    字节 5..12  : 数据(8 字节, 不足补 0)

"""
import socket
import time

from .parser import FDILinkAssembler, parse_fdilink_payload, parse_fdi_can
import struct

FRAME_LEN = 13
INFO_DLC = 0x0F
STREAM_GAP_SEC = 0.3
UDP_RECEIVE_BUFFER = 1024 * 1024
UDP_MAX_DATAGRAM = 65535


class GcanClient(object):
    """主动连接网关的 TCP 端口，或在本地接收网关推送的 UDP 数据。"""

    def __init__(self, host, port, reconnect_interval=2.0, timeout=1.0, logger=None,
                 *, transport="tcp"):
        if transport not in ("tcp", "udp"):
            raise ValueError("transport 必须为 tcp 或 udp")
        self.host = host
        self.port = int(port)
        self.transport = transport
        self.reconnect_interval = float(reconnect_interval)
        self.timeout = float(timeout)
        self._logger = logger
        self.status = {"connected": False, "units": 0, "frames": 0,
                       "reconnects": 0, "last_error": ""}

    def _log(self, msg):
        if self._logger:
            self._logger(msg)

    def units(self, deadline=None, *, stop_event=None):
        """按网关顺序产出 13 字节的 GCAN 帧。"""
        if self.transport == "udp":
            yield from self._udp_units(deadline, stop_event)
            return

        sock = None
        buf = bytearray()
        last_chunk_at = None
        recv_wait = 0.0
        while stop_event is None or not stop_event.is_set():
            if deadline is not None and time.time() > deadline:
                return
            if sock is None:
                try:
                    sock = socket.create_connection((self.host, self.port), timeout=5)
                    sock.settimeout(self.timeout)
                    self.status["connected"] = True
                    self.status["last_error"] = ""
                    self._log("已连接 GCAN-212 %s:%d" % (self.host, self.port))
                except OSError as e:
                    self.status["connected"] = False
                    self.status["last_error"] = str(e)
                    self._log("连接 %s:%d 失败: %s (%.0f 秒后重试)"
                              % (self.host, self.port, e, self.reconnect_interval))
                    time.sleep(self.reconnect_interval)
                    continue
            try:
                recv_started_at = time.monotonic()
                chunk = sock.recv(4096)
            except socket.timeout:
                recv_wait += time.monotonic() - recv_started_at
                continue
            except OSError as e:
                self.status["connected"] = False
                self.status["last_error"] = str(e)
                chunk = b""
            if not chunk:
                self.status["connected"] = False
                self.status["reconnects"] += 1
                self._log("设备断开连接, 重连中...")
                try:
                    sock.close()
                except OSError:
                    pass
                sock = None
                last_chunk_at = None
                recv_wait = 0.0
                continue
            chunk_at = time.monotonic()
            recv_wait += chunk_at - recv_started_at
            if last_chunk_at is not None and chunk_at - last_chunk_at >= STREAM_GAP_SEC:
                gap = chunk_at - last_chunk_at
                self._log("GCAN TCP chunk gap %.3fs (recv_wait=%.3fs, between_reads=%.3fs, bytes=%d)"
                          % (gap, recv_wait, max(0.0, gap - recv_wait), len(chunk)))
            last_chunk_at = chunk_at
            recv_wait = 0.0
            buf.extend(chunk)
            while len(buf) >= FRAME_LEN:
                unit = bytes(buf[:FRAME_LEN])
                del buf[:FRAME_LEN]
                self.status["units"] += 1
                yield unit

    def _udp_units(self, deadline, stop_event):
        last_packet_at = None
        last_rejection_at = None
        recv_wait = 0.0
        try:
            source_ip = socket.gethostbyname(self.host)
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, UDP_RECEIVE_BUFFER)
                sock.bind(("0.0.0.0", self.port))
                sock.settimeout(min(self.timeout, STREAM_GAP_SEC))
                self._log("GCAN UDP 监听 0.0.0.0:%d，来源 %s，接收缓冲 %d 字节"
                          % (self.port, source_ip, sock.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)))
                while stop_event is None or not stop_event.is_set():
                    if deadline is not None and time.time() >= deadline:
                        return
                    recv_started_at = time.monotonic()
                    try:
                        packet, remote = sock.recvfrom(UDP_MAX_DATAGRAM)
                    except socket.timeout:
                        recv_wait += time.monotonic() - recv_started_at
                        continue
                    packet_at = time.monotonic()
                    recv_wait += packet_at - recv_started_at
                    if remote[0] != source_ip or not packet or len(packet) % FRAME_LEN:
                        if last_rejection_at is None or packet_at - last_rejection_at >= 5.0:
                            self._log("GCAN UDP 丢弃来源 %s 的 %d 字节数据报，需来自 %s 且长度为 13 的正整数倍"
                                      % (remote[0], len(packet), source_ip))
                            last_rejection_at = packet_at
                        continue
                    if last_packet_at is None:
                        self.status["connected"] = True
                        self._log("GCAN UDP 已收到网关 %s 的数据" % source_ip)
                    elif packet_at - last_packet_at >= STREAM_GAP_SEC:
                        gap = packet_at - last_packet_at
                        self._log("GCAN UDP datagram gap %.3fs (recv_wait=%.3fs, between_reads=%.3fs, bytes=%d)"
                                  % (gap, recv_wait, max(0.0, gap - recv_wait), len(packet)))
                    last_packet_at = packet_at
                    recv_wait = 0.0
                    for offset in range(0, len(packet), FRAME_LEN):
                        self.status["units"] += 1
                        yield packet[offset:offset + FRAME_LEN]
        except OSError as exc:
            self.status["last_error"] = str(exc)
            self._log("GCAN UDP 接收失败: %s" % exc)
        finally:
            self.status["connected"] = False


class FrameSource(object):
    """把 GCAN-212 的 13 字节帧还原成 FDILink 帧并解码。"""

    def __init__(self, mode="fdilink", endian="little"):
        self.asm = FDILinkAssembler()
        self.mode = mode
        self.endian = endian
        self.frames = 0

    def feed_unit(self, unit):
        """返回 [(msg_name, fields, raw_fdilink_bytes), ...]"""
        dlc = unit[0] & INFO_DLC
        if dlc > 8:
            return []                     # 心跳/状态帧, 跳过
        data = unit[5:5 + dlc]
        # Each CAN ID carries an independent byte stream. Other bus traffic
        # must not be inserted between fragments of an FDILink frame.
        can_id = int.from_bytes(unit[1:5], "big")
        out = []
        if self.mode in ("fdilink", "auto"):
            for cmd, seq, pl in self.asm.feed(can_id, data):
                name, fields = parse_fdilink_payload(cmd, pl, True)
                # 还原成完整 FDILink 帧(CRC 可由内容重算, 与原始帧逐字节一致):
                #   FC | 类别 | 长度 | 流水号 | CRC8 | CRC16(2) | 载荷 | FD
                from .parser import crc8, crc16
                c8 = crc8(bytes([0xFC, cmd, len(pl), seq]))
                c16 = crc16(pl)
                raw = (bytes([0xFC, cmd, len(pl), seq, c8, (c16 >> 8) & 0xFF,
                              c16 & 0xFF]) + pl + b"\xFD")
                out.append((name, fields, raw))
        if not out and self.mode in ("fdi_can", "auto"):
            name, fields = parse_fdi_can(can_id, data, self.endian == "big")
            if name:
                out.append((name, fields, data))
        self.frames += len(out)
        return out
