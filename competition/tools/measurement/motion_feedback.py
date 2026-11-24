"""Carry a released field posterior to a newer, measured OTOS epoch."""
from bisect import bisect_right
from collections import deque
import math
from threading import Lock

from curve_translation_quality import TranslationQuality


class MotionHistory:
    def __init__(self):
        self.lock = Lock()
        self.points = deque(maxlen=96)
        self.quality = TranslationQuality(timing_aware=True, map_backed=True)
        self.fault_t = -math.inf
        self.latest = None

    def observe(self, sample):
        values = (sample.t, sample.x, sample.y, sample.h, sample.vx, sample.vy, sample.vh)
        with self.lock:
            previous = self.latest
            valid = all(map(math.isfinite, values))
            if not valid or (previous and sample.t <= previous.t):
                self.points.clear()
                self.fault_t = previous.t if previous else math.inf
                self.latest = None
                self.quality = TranslationQuality(timing_aware=True, map_backed=True)
                return
            self.latest = sample
            if previous and sample.t-previous.t > .10:
                self.points.clear()
                self.fault_t = sample.t
            healthy = self.quality.update(sample, sample.t)["translation_used"]
            if not healthy or sample.otos_status_raw & 0xC2:
                self.points.clear()
                self.fault_t = sample.t
                return
            if self.fault_t == math.inf:
                self.fault_t = sample.t
            distance = 0.
            if self.points:
                _, x, y, _, d = self.points[-1]
                distance = d + math.hypot(sample.x-x, sample.y-y)
            self.points.append((sample.t, sample.x, sample.y, math.radians(sample.h), distance))

    def extend(self, snap, now):
        if not snap:
            return snap
        with self.lock:
            quality = snap.get("translation_quality") or {}
            if snap["last_source"] < self.fault_t and (
                quality.get("translation_used") or not quality.get("map_backed_translation")
                or self.latest is None or self.latest.otos_status_raw & 0x80
            ):
                raise ValueError("waiting for fusion to process OTOS fault")
            points, s = self.points, self.latest
            if not points or not quality.get("translation_used") or not 0 <= now-s.t <= .05:
                return snap
            anchor = snap.get("motion_anchor")
            t = anchor[0] if anchor is not None else snap["row"][0]
            if (not points[0][0] <= t <= s.t or s.t-t > .12
                    or (anchor is None and t-snap["last_source"] > .05)):
                return snap
            j = bisect_right(points, t, key=lambda p: p[0])
            a, b = points[j-1], points[min(j, len(points)-1)]
            f = (t-a[0])/(b[0]-a[0]) if b[0] > a[0] else 0.
            dx = s.x - (a[1] + f*(b[1]-a[1]))
            dy = s.y - (a[2] + f*(b[2]-a[2]))
            heading = a[3]+f*math.remainder(b[3]-a[3], 2*math.pi)
            # The posterior's travel integral ends at last_source, which may
            # precede its predicted pose epoch. Count translation from there.
            k = bisect_right(points, snap["last_source"], key=lambda p: p[0])
            old_travel = snap.get("otos_map_travel_m")
            travel = None
            if k and old_travel is not None and math.isfinite(old_travel):
                travel = old_travel + points[-1][4]-points[k-1][4]
            # The map worker can finish a sweep whose midpoint is ahead of the
            # last OTOS sample it has processed. The motion owner already has
            # that period of measured motion. Include the whole crossing sample
            # at the boundary, just as the estimator's travel guard does.
            map_t = snap.get("last_map")
            if map_t is not None and points[0][0] <= map_t <= s.t:
                m = bisect_right(points, map_t, key=lambda p: p[0])-1
                travel = max(travel or 0., points[-1][4]-points[m][4])
            if travel is None:
                return snap
        row = list(snap.get("navigation_row", snap["row"]))
        if anchor is not None:
            began, duration, first, last = snap["motion_blend"]
            f = min(1., max(0., (s.t-began)/duration))
            row[1:4] = (anchor[1]+first[0]+f*(last[0]-first[0]),
                        anchor[2]+first[1]+f*(last[1]-first[1]), anchor[3])
        angle = row[3]-heading
        c, sn = math.cos(angle), math.sin(angle)
        row[:7] = (s.t, row[1]+c*dx-sn*dy, row[2]+sn*dx+c*dy,
                   math.remainder(math.radians(s.h)+angle, 2*math.pi),
                   c*s.vx-sn*s.vy, sn*s.vx+c*s.vy, math.radians(s.vh))
        return dict(snap, row=row, navigation_row=row, last_source=s.t,
                    otos_map_travel_m=travel, motion_propagated=True)
