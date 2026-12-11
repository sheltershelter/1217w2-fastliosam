"""Regression tests for GCAN transport and interleaved CAN traffic."""
from concurrent.futures import ThreadPoolExecutor
import socket
import struct
from threading import Event
import time

from deta100_ins.gcan import FrameSource, GcanClient, STREAM_GAP_SEC
from deta100_ins.parser import crc8, crc16


def fdilink(cmd, payload):
    header = bytes((0xFC, cmd, len(payload), 0))
    checksum = crc16(payload)
    return header + bytes((crc8(header), checksum >> 8, checksum & 255)) + payload + b'\xfd'


def fragments(can_id, frame):
    return [bytes((len(data),)) + can_id.to_bytes(4, 'big') + data.ljust(8, b'\0')
            for offset in range(0, len(frame), 8)
            for data in [frame[offset:offset + 8]]]


def test_other_can_traffic_does_not_corrupt_system_state():
    source = FrameSource()
    frame = fdilink(0x50, bytes(110))
    output = []
    for fragment in fragments(0, frame):
        output.extend(source.feed_unit(fragment))
        output.extend(source.feed_unit(fragments(0x60B, b'othercan')[0]))
    assert len(output) == 1
    assert output[0][0] == 'MSG_SYS_STATE'
    assert output[0][2] == frame
    assert source.asm.stats['crc_fail'] == 0


def test_two_interleaved_fdilink_streams_remain_independent():
    source = FrameSource()
    frames = [fdilink(0x53, struct.pack('<HH', 0, status)) for status in (0x67, 0x6F)]
    streams = [fragments(can_id, frame) for can_id, frame in zip((0, 0x60A), frames)]
    output = []
    for pair in zip(*streams):
        for fragment in pair:
            output.extend(source.feed_unit(fragment))
    assert [item[2] for item in output] == frames
    assert source.asm.stats['crc_fail'] == 0


def test_udp_discards_wrong_source_and_partial_datagrams_and_recovers_after_loss():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
        reservation.bind(('127.0.0.1', 0))
        port = reservation.getsockname()[1]
    ready = Event()
    logs = []

    def log(message):
        logs.append(message)
        if 'GCAN UDP 监听' in message:
            ready.set()

    frame = fdilink(0x50, bytes(110))
    next_frame = fdilink(0x50, bytes([1]) + bytes(109))
    partial = fragments(0, frame)
    complete = fragments(0, next_frame)
    client = GcanClient('127.0.0.1', port, transport='udp', logger=log, timeout=0.05)
    with ThreadPoolExecutor(max_workers=1) as pool, \
         socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as gateway, \
         socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as other:
        gateway.bind(('127.0.0.1', 0))
        other.bind(('127.0.0.2', 0))
        result = pool.submit(list, client.units(deadline=time.time() + 0.85))
        assert ready.wait(0.4)
        target = ('127.0.0.1', port)
        other.sendto(b''.join(complete), target)
        gateway.sendto(partial[0][:9], target)
        gateway.sendto(partial[0][9:], target)
        gateway.sendto(partial[0], target)
        time.sleep(STREAM_GAP_SEC + 0.05)
        # One CAN fragment of the first FDILink frame never arrives.
        gateway.sendto(b''.join(partial[2:]), target)
        gateway.sendto(b''.join(complete), target)
        accepted = result.result(timeout=2)

    assert accepted == partial[:1] + partial[2:] + complete
    source = FrameSource()
    assert [msg[2] for unit in accepted for msg in source.feed_unit(unit)] == [next_frame]
    assert source.asm.stats['crc_fail'] == 1
    assert any('GCAN UDP datagram gap' in message for message in logs)


def test_udp_idle_listener_stops_and_releases_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
        reservation.bind(('127.0.0.1', 0))
        port = reservation.getsockname()[1]
    ready = Event()
    stop = Event()
    client = GcanClient('127.0.0.1', port, transport='udp', logger=lambda _: ready.set())
    with ThreadPoolExecutor(max_workers=1) as pool:
        result = pool.submit(list, client.units(deadline=time.time() + 2, stop_event=stop))
        assert ready.wait(1)
        stop.set()
        assert result.result(timeout=1) == []
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as listener:
        listener.bind(('127.0.0.1', port))


def test_tcp_is_default_and_reads_the_stream_in_gcan_units():
    first, second = fragments(0, fdilink(0x53, struct.pack('<HH', 0, 0x67)))
    with socket.socket() as server, ThreadPoolExecutor(max_workers=1) as pool:
        server.bind(('127.0.0.1', 0))
        server.listen()
        server.settimeout(1)
        host, port = server.getsockname()
        client = GcanClient(host, port, timeout=0.1)
        units = client.units(deadline=time.time() + 1)
        result = pool.submit(next, units)
        with server.accept()[0] as peer:
            peer.sendall(first[:9])
            peer.sendall(first[9:] + second)
            assert result.result(timeout=1) == first
            assert next(units) == second
        units.close()
