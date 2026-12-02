"""Bounded decoder for plain ROS2 CDR sensor_msgs/msg/LaserScan, no ROS runtime.

Native bytes stay authoritative. Supports XCDR1 LE/BE encapsulation only; other
representations fail explicitly instead of guessing field offsets.
"""
import struct
from types import SimpleNamespace as NS


def decode_laserscan(raw):
    if len(raw) < 4 or raw[:2] not in (b"\x00\x01", b"\x00\x00"):
        raise ValueError("Unsupported LaserScan CDR encapsulation")
    endian = "<" if raw[:2] == b"\x00\x01" else ">"
    offset = 4

    def unpack(fmt):
        nonlocal offset
        offset = 4 + ((offset-4+3)//4)*4
        size = struct.calcsize(endian+fmt)
        if offset+size > len(raw):
            raise ValueError("Truncated LaserScan CDR")
        result = struct.unpack_from(endian+fmt, raw, offset)
        offset += size
        return result

    sec, nano = unpack("iI")
    size, = unpack("I")
    if size < 1 or size > 65536 or offset+size > len(raw) or raw[offset+size-1] != 0:
        raise ValueError("Invalid CDR frame string")
    frame = raw[offset:offset+size-1].decode("utf-8")
    offset += size
    names = ("angle_min", "angle_max", "angle_increment", "time_increment", "scan_time", "range_min", "range_max")
    fields = dict(zip(names, unpack("7f")))
    for name in ("ranges", "intensities"):
        count, = unpack("I")
        if count > 1000000:
            raise ValueError("Unreasonable CDR array bound")
        fields[name] = unpack(f"{count}f")
    if offset != len(raw):
        raise ValueError("Unexpected bytes after LaserScan")
    return NS(header=NS(stamp=NS(sec=sec, nanosec=nano), frame_id=frame), **fields)
