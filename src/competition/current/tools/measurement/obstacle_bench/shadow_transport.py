"""Bounded, try-lock-only handoff for the survey's perception observer."""

from contextlib import contextmanager
import json
import mmap
import os
import struct

try:
    import fcntl
except ImportError:
    import msvcrt
    fcntl = None


CAPACITY = {"rgb": 2*1024*1024, "lidar": 64*1024, "left": 16*1024, "right": 16*1024}
ACCEPTED_LIDAR_CAPACITY = CAPACITY["lidar"]
HEADER = struct.Struct("<QII")


class Mailbox:
    def __init__(self, directory, source, *, create=False, capacity=None):
        self.capacity = CAPACITY[source] if capacity is None else capacity
        size = HEADER.size + self.capacity
        self.fd = os.open(directory/(source+".mailbox"), os.O_RDWR | (os.O_CREAT | os.O_EXCL if create else 0), 0o600)
        try:
            if create:
                os.ftruncate(self.fd, size)
            self.buffer = mmap.mmap(self.fd, size)
        except BaseException:
            os.close(self.fd)
            raise
        self.sequence = 0

    @contextmanager
    def locked(self):
        try:
            if fcntl is None:
                msvcrt.locking(self.fd, msvcrt.LK_NBLCK, 1)
            else:
                fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as error:
            if error.errno not in (11, 13):
                raise
            yield False
            return
        try:
            yield True
        finally:
            if fcntl is None:
                msvcrt.locking(self.fd, msvcrt.LK_UNLCK, 1)
            else:
                fcntl.flock(self.fd, fcntl.LOCK_UN)

    def put(self, metadata, blocks):
        self.sequence += 1
        sizes = [memoryview(block).nbytes for block in blocks]
        header = json.dumps(metadata, separators=(",", ":"), allow_nan=False).encode()
        if len(header) + sum(sizes) > self.capacity:
            raise ValueError("Sensor packet exceeds its mailbox capacity")
        with self.locked() as taken:
            if not taken:
                return False
            HEADER.pack_into(self.buffer, 0, self.sequence, len(header), sum(sizes))
            cursor = HEADER.size
            self.buffer[cursor:cursor+len(header)] = header
            cursor += len(header)
            for block, size in zip(blocks, sizes):
                self.buffer[cursor:cursor+size] = memoryview(block).cast("B")
                cursor += size
        return True

    def take(self, after, *, hint=False):
        # An unlocked sequence read can skip an idle poll. A packet is only
        # copied after the try-lock and the sequence check inside the lock.
        if hint and HEADER.unpack_from(self.buffer)[0] <= after:
            return None
        with self.locked() as taken:
            if not taken:
                return None
            sequence, header_size, data_size = HEADER.unpack_from(self.buffer)
            if sequence <= after:
                return None
            start = HEADER.size
            data_start = start+header_size
            header = self.buffer[start:data_start]
            data = self.buffer[data_start:data_start+data_size]
        return sequence, json.loads(header), data

    def close(self):
        self.buffer.close()
        os.close(self.fd)


class ScanTap:
    """Copy a validated sweep after the live localization owner gets it."""

    def __init__(self, directory):
        from pathlib import Path

        self.mailbox = Mailbox(Path(directory), "lidar")

    def write(self, scan, received):
        import numpy as np

        age = scan.ros_now_s-scan.header_stamp_s
        interval = scan.time_increment
        if (scan.header_stamp_s <= 1 or not -.02 <= age <= .35 or not 0 < interval < .002
                or not len(scan.ranges) or age-(len(scan.ranges)-1)*interval/2 < -.002):
            return True
        meta = dict(received=received, capture=received-age, time_increment=interval,
                    angle_min=scan.angle_min, angle_increment=scan.angle_increment,
                    range_min=scan.range_min, range_max=scan.range_max)
        return self.mailbox.put(meta, (np.asarray(scan.ranges, dtype="<f4"),))

    def close(self):
        self.mailbox.close()
