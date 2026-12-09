"""Strict CDR1 decoder for the frozen classical eight-byte can_bus/Frame.

No ROS, transport, timing or motor interface. The caller still owns source,
epoch, chronology, physical guards and STOP. Unknown layouts fail closed.
"""
from dataclasses import dataclass
import struct


@dataclass(frozen=True, slots=True)
class ClassicFrame:
    can_id: int
    channel: int
    extended: bool
    rtr: bool
    error: bool
    fd: bool
    brs: bool
    length: int
    data: bytes
    received_steady: int


def classic_frame(data):
    view = memoryview(data)
    if len(view) < 20 or bytes(view[:4]) not in (b'\x00\x00\x00\x00', b'\x00\x01\x00\x00'):
        raise ValueError('Classical Frame CDR1 encapsulation required')
    endian = '<' if view[1] else '>'
    # Header.stamp uses32-bit alignment. Timestamp is metadata, not our clock.
    nanosecond, size = struct.unpack_from(endian+'II', view, 8)
    if nanosecond >= 1000000000 or not 1 <= size <= 4096 or 16+size > len(view):
        raise ValueError('Invalid Frame header')
    end = 16+size
    if view[end-1] != 0:
        raise ValueError('Unterminated Frame frame_id')
    frame_id = bytes(view[16:end-1]).decode('utf-8')
    if '\x00' in frame_id:
        raise ValueError('Embedded null in Frame frame_id')
    cursor = (end+3) & ~3
    if cursor+11 > len(view):
        raise ValueError('Truncated Frame metadata')
    can_id = struct.unpack_from(endian+'I', view, cursor)[0]
    channel, extended, rtr, error, fd, brs, length = view[cursor+4:cursor+11]
    if can_id > 2047 or any((channel, extended, rtr, error, fd, brs)) or length != 8:
        raise ValueError('Only standard classical eight-byte channel0 frames allowed')
    cursor = (cursor+11+3) & ~3
    if cursor+12 > len(view) or struct.unpack_from(endian+'I', view, cursor)[0] != 8:
        raise ValueError('Frame data sequence must contain exactly8 bytes')
    payload = bytes(view[cursor+4:cursor+12])
    cursor += 12
    # CDR alignment is relative to the payload AFTER the4-byte encapsulation.
    cursor = 4+((cursor-4+7) & ~7)
    if cursor+8 != len(view):
        raise ValueError('Truncated or extended Frame timestamp/layout')
    received = struct.unpack_from(endian+'Q', view, cursor)[0]
    return ClassicFrame(can_id, 0, False, False, False, False, False, 8, payload, received)
