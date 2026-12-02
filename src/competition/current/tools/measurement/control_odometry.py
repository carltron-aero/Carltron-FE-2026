"""Sensor-rate local motion with asynchronously released field alignment.

Shadow comparison only. One owner calls observe() for each admitted OTOS
read. A completed EKF/map result may supply a new immutable reference. Both
coordinate frames must refer to the same instant before changing alignment.
"""
from bisect import bisect_left
from collections import deque
from dataclasses import dataclass
import math
import time

from curve_translation_quality import TranslationQuality


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


@dataclass(frozen=True)
class FieldReference:
    map_t: float
    pose_t: float
    released_t: float
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class LocalPose:
    t: float
    x: float
    y: float
    yaw: float
    distance: float


class ControlOdometry:
    def __init__(self):
        self.health = TranslationQuality(timing_aware=True, map_backed=True)
        self.history = deque(maxlen=256)
        self.reference = None
        self.last_sample_t = -math.inf
        self.pose = None
        self.map_distance = 0.
        self.reason = 'awaiting reference'

    def invalidate(self, reason):
        self.history.clear()
        self.reference = self.pose = None
        self.reason = reason

    def at(self, t):
        hist = self.history
        if not hist or t < hist[0].t or t > hist[-1].t:
            return None
        i = bisect_left(hist, t, key=lambda p: p.t)
        b = hist[i]
        if b.t == t:
            return b
        a = hist[i-1]
        fraction = (t-a.t)/(b.t-a.t)
        return LocalPose(t, a.x+fraction*(b.x-a.x), a.y+fraction*(b.y-a.y),
                         a.yaw+fraction*wrap(b.yaw-a.yaw), a.distance+fraction*(b.distance-a.distance))

    def observe(self, sample, ref, now):
        if not all(math.isfinite(v) for v in (sample.t, sample.x, sample.y, sample.h,
                                               sample.vx, sample.vy, sample.vh, now)):
            self.invalidate('nonfinite OTOS')
            self.health = TranslationQuality(timing_aware=True, map_backed=True)
            return
        if sample.t <= self.last_sample_t or sample.t > now:
            self.invalidate('OTOS time discontinuity')
            return
        # The consumer detects silence at 50 ms. OTOS position is cumulative:
        # continuity can still be checked on a subsequent read within the
        # 120 ms increment-validation window using distance and velocity.
        if self.last_sample_t != -math.inf and sample.t-self.last_sample_t > .12:
            self.invalidate('OTOS gap')
        self.last_sample_t = sample.t
        quality = self.health.update(sample, now)
        if sample.otos_status_raw & 0x80 or not quality['translation_used']:
            self.invalidate('OTOS unavailable')
            return
        last = self.history[-1] if self.history else None
        travelled = last.distance + math.hypot(sample.x-last.x, sample.y-last.y) if last else 0.
        point = LocalPose(sample.t, sample.x, sample.y, math.radians(sample.h), travelled)
        self.history.append(point)
        if (ref and ref is not self.reference and ref.map_t <= ref.pose_t <= ref.released_t <= now
                and all(math.isfinite(v) for v in (ref.x, ref.y, ref.yaw))
                and (self.reference is None or ref.map_t > self.reference.map_t)):
            local = self.at(ref.pose_t)
            map_local = self.at(ref.map_t)
            if local and map_local:
                self.reference = ref
                self.local_anchor = local
                self.map_distance = map_local.distance
                angle = ref.yaw-local.yaw
                self.c, self.s = math.cos(angle), math.sin(angle)
        if self.reference is None:
            return
        base = self.local_anchor
        dx, dy = point.x-base.x, point.y-base.y
        ref = self.reference
        self.pose = LocalPose(point.t, ref.x+self.c*dx-self.s*dy, ref.y+self.s*dx+self.c*dy,
                              wrap(ref.yaw+point.yaw-base.yaw), travelled-self.map_distance)
        self.reason = ''

    def status(self, now):
        if self.pose is None:
            return self.reason
        if not 0 <= now-self.pose.t <= .05:
            return 'OTOS stale'
        if now-self.reference.map_t > .6:
            return 'map stale'
        if self.pose.distance >= .20:
            return 'travel exhausted'
        return 'slow' if self.pose.distance >= .12 else 'qualified'


class ControlOdometryRecorder:
    """One OTOS writer and one immutable map reference. No consumer can command motion."""
    def __init__(self):
        from curve_runtime_timing import RuntimeTiming
        self.model = ControlOdometry()
        self.timing = RuntimeTiming(capacity=5000)
        self.reference = None
        self.rows = deque(maxlen=36000)
        self.reader_cycles = deque(maxlen=36000)
        self.transport = deque(maxlen=36000)
        self.cycle_count = 0
        self.count = 0
        self.error = None

    def release_map(self, map_t, pose):
        pose_t, x, y, yaw = pose[:4]
        self.reference = FieldReference(map_t, pose_t, time.monotonic(), x, y, yaw)

    def observe(self, sample):
        if self.error is not None:
            return
        try:
            entered = time.monotonic()
            self.model.observe(sample, self.reference, entered)
            pose = self.model.pose
            anchor = self.model.reference
            completed = time.monotonic()
            self.rows.append((sample.t, entered, completed, self.model.status(completed),
                              anchor.map_t if anchor else None,
                              pose.x if pose else None, pose.y if pose else None,
                              pose.yaw if pose else None, pose.distance if pose else None))
            self.count += 1
        except Exception as exc:
            # A diagnostic failure must not interrupt the mission's OTOS reader.
            self.error = f'{type(exc).__name__}: {exc}'

    def record_reader_cycle(self, entered, before, completed, handled, checked_status):
        self.reader_cycles.append((entered,before,completed,handled,checked_status))
        self.cycle_count += 1

    def record_transport(self, sequence, source, sent, received, handled):
        self.transport.append((sequence, source, sent, received, handled))

    def report(self):
        rows = list(self.rows)
        return dict(authority=False, error=self.error, samples=self.count, evicted=self.count-len(rows),
                    runtime=self.timing.close(), reader_cycles=list(self.reader_cycles),
                    reader_evicted=self.cycle_count-len(self.reader_cycles),
                    reader_columns=['loop_entered_s','read_started_s','read_completed_s','handling_completed_s','checked_status'],
                    transport=list(self.transport),
                    transport_columns=['sequence','source_s','send_entry_s','received_s','handled_s'],
                    columns=['source_s','entered_s','completed_s','status','map_source_s',
                             'field_x_m','field_y_m','field_yaw_rad','travel_m'], rows=rows)
