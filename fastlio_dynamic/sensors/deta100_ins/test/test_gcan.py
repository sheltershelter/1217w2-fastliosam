"""Regression tests for interleaved traffic on the GCAN bus."""
import struct

from deta100_ins.gcan import FrameSource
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
