# -*- coding: utf-8 -*-
"""GCAN-212 以太网 CAN 网关的 TCP 客户端 + GCAN 帧 -> FDILink 帧的还原。

GCAN-212 每个 CAN 帧在以太网上是 **13 字节**:
    字节 0      : 帧信息(低 4 位 = DLC, >8 表示心跳/状态帧)
    字节 1..4   : CAN ID (大端)
    字节 5..12  : 数据(8 字节, 不足补 0)

注意: GCAN-212 **没有 SocketCAN 驱动**, 只能走 TCP(TCP-Server / TCP-Client / UDP)。
"""
import socket
import time

from .parser import FDILinkAssembler, parse_fdilink_payload, parse_fdi_can
import struct

FRAME_LEN = 13
INFO_DLC = 0x0F
STREAM_GAP_SEC = 0.3


class GcanClient(object):
    """GCAN-212 TCP 客户端(我们主动连网关的数据端口)。"""

    def __init__(self, host, port, reconnect_interval=2.0, timeout=1.0, logger=None):
        self.host = host
        self.port = int(port)
        self.reconnect_interval = float(reconnect_interval)
        self.timeout = float(timeout)
        self._logger = logger
        self.status = {"connected": False, "units": 0, "frames": 0,
                       "reconnects": 0, "last_error": ""}

    def _log(self, msg):
        if self._logger:
            self._logger(msg)

    def units(self, deadline=None, stop_event=None):
        """连上设备, 不断 yield 13 字节的 GCAN 帧。断线自动重连。"""
        sock = None
        buf = bytearray()
        last_chunk_at = None
        recv_wait = 0.0
        while stop_event is None or not stop_event.is_set():
            if deadline is not None and time.time() > deadline:
                break
            if sock is None:
                try:
                    connect_timeout = 5 if stop_event is None else min(5, self.timeout)
                    sock = socket.create_connection((self.host, self.port), timeout=connect_timeout)
                    sock.settimeout(self.timeout)
                    self.status["connected"] = True
                    self.status["last_error"] = ""
                    self._log("已连接 GCAN-212 %s:%d" % (self.host, self.port))
                except OSError as e:
                    self.status["connected"] = False
                    self.status["last_error"] = str(e)
                    if stop_event is not None and stop_event.is_set():
                        break
                    self._log("连接 %s:%d 失败: %s (%.0f 秒后重试)"
                              % (self.host, self.port, e, self.reconnect_interval))
                    if stop_event is None:
                        time.sleep(self.reconnect_interval)
                    else:
                        stop_event.wait(self.reconnect_interval)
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
        if sock is not None:
            sock.close()
        self.status["connected"] = False


class GcanUdpReceiver:
    """Receive complete GCAN units sent to a local UDP port by the gateway."""

    def __init__(self, host, port, logger=None):
        self.host = socket.gethostbyname(host)
        self.port = int(port)
        self._logger = logger
        self.status = {"connected": False, "units": 0}

    def units(self, stop_event):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.settimeout(0.5)
            sock.bind(("", self.port))
            if self._logger:
                self._logger(f"监听 UDP {self.port}，接收来自 {self.host} 的 GCAN 数据")
            try:
                while not stop_event.is_set():
                    try:
                        packet, peer = sock.recvfrom(65535)
                    except socket.timeout:
                        self.status["connected"] = False
                        continue
                    if peer[0] != self.host or not packet or len(packet) % FRAME_LEN:
                        continue
                    self.status["connected"] = True
                    for offset in range(0, len(packet), FRAME_LEN):
                        self.status["units"] += 1
                        yield packet[offset:offset + FRAME_LEN]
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
