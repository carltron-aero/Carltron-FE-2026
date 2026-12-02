"""SEN0581 / MaixSense-A010 USB framing, independently implemented.

Protocol references, checked 2026-11-17:
https://wiki.sipeed.com/hardware/en/maixsense/maixsense-a010/at_command_en.html
https://wiki.sipeed.com/hardware/zh/maixsense/maixsense-a010/code.html
The header, including its undocumented fields, is retained in every packet.
"""

from dataclasses import dataclass
import struct


@dataclass(frozen=True)
class Frame:
    packet: bytes
    width: int
    height: int
    frame_id: int

    @property
    def pixels(self):
        return self.packet[20:-2]

    @property
    def exposure_code(self):
        return decode_exposure_code(self.packet[8:12])


def decode_exposure_code(field):
    """Interpret Sipeed COMTool's exposure bit groups. Time units are unverified."""
    if len(field) != 4:
        return None
    low, middle_low, middle_high, high = field
    if middle_low > 15 or high > 15:
        return None
    code = low | (middle_low << 8) | (middle_high << 12) | (high << 20)
    return code or None


def distance_mm(value, unit_mm):
    """Decode the requested UNIT setting, without claiming calibration."""
    if unit_mm:
        return value * unit_mm
    return (value / 5.1) ** 2


class Parser:
    """Keep incomplete packets and resynchronise after corrupt USB bytes."""

    def __init__(self):
        self.buffer = bytearray()
        self.accepted = 0
        self.bad_packets = 0
        self.discarded_bytes = 0

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while self.buffer:
            start = self.buffer.find(b"\x00\xff")
            if start < 0:
                keep = int(self.buffer[-1] == 0)
                discard = len(self.buffer) - keep
                self.discarded_bytes += discard
                del self.buffer[:discard]
                break
            if start:
                self.discarded_bytes += start
                del self.buffer[:start]
            if len(self.buffer) < 4:
                break
            length = struct.unpack_from("<H", self.buffer, 2)[0]
            if length not in (641, 2516, 10016):
                self._reject()
                continue
            if len(self.buffer) < 20:
                break
            height, width = self.buffer[14:16]
            if height not in (25, 50, 100) or width != height or length != 16 + width * height:
                self._reject()
                continue
            total = length + 6
            if len(self.buffer) < total:
                break
            packet = bytes(self.buffer[:total])
            if packet[-1] not in (0xCC, 0xDD) or sum(packet[:-2]) & 255 != packet[-2]:
                self._reject()
                continue
            del self.buffer[:total]
            frame_id = struct.unpack_from("<H", packet, 16)[0]
            frames.append(Frame(packet, width, height, frame_id))
            self.accepted += 1
        return frames

    def _reject(self):
        del self.buffer[0]
        self.bad_packets += 1
        self.discarded_bytes += 1


def demo_packet(frame_id, width, pixels):
    """Create explicitly synthetic input for preview and transport tests."""
    header = bytearray(20)
    header[:2] = b"\x00\xff"
    struct.pack_into("<H", header, 2, 16 + width * width)
    header[14:16] = bytes((width, width))
    struct.pack_into("<H", header, 16, frame_id % 4096)
    packet = bytes(header) + bytes(pixels)
    return packet + bytes((sum(packet) & 255, 0xDD))
