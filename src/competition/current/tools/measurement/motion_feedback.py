"""Carry a released field posterior to a newer, measured OTOS epoch."""
from bisect import bisect_right
from collections import deque
import math
from threading import Lock

from curve_map_backed_translation import map_backed_health
from curve_translation_quality import TranslationQuality


class MotionHistory:
    def __init__(self, *, handoff_s=0.):
        self.lock = Lock()
        self.points = deque(maxlen=96)
        self.quality = TranslationQuality(timing_aware=True, map_backed=True)
        self.handoff_s = handoff_s
        self.suspect_since = None
        self.consecutive_suspect = 0
        self.soft_handoff = False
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
                self.soft_handoff = False
                self.suspect_since = None
                self.consecutive_suspect = 0
                return
            self.latest = sample
            if previous and sample.t-previous.t > .10:
                self.points.clear()
                self.fault_t = sample.t
            quality = self.quality.update(sample, sample.t)
            status_fault = sample.otos_status_raw & 0xC2
            if self.handoff_s:
                reasons = quality.get("reasons")
                if reasons or status_fault:
                    soft = (not status_fault and reasons == ["increment_velocity_disagreement"]
                            and quality["increment_consistency"]["residual_m"] < .025)
                    if self.suspect_since is None:
                        self.suspect_since = sample.t
                        self.soft_handoff = soft
                    self.consecutive_suspect += 1
                    self.soft_handoff = self.soft_handoff and soft and self.consecutive_suspect < 4
                else:
                    self.consecutive_suspect = 0
                    if quality["translation_used"]:
                        self.suspect_since = None
            if not quality["translation_used"] or status_fault:
                self.points.clear()
                # A clean sample inside the local recovery window cannot be
                # used for motion extension, but it is not a new fault that
                # the independent estimator has to acknowledge.
                if quality.get("reasons") or status_fault:
                    self.fault_t = sample.t
                return
            if self.fault_t == math.inf:
                self.fault_t = sample.t
            distance = 0.
            if self.points:
                _, x, y, _, d = self.points[-1]
                distance = d + math.hypot(sample.x-x, sample.y-y)
            self.points.append((sample.t, sample.x, sample.y, math.radians(sample.h), distance))

    def forward_speed(self, sample):
        """Estimate signed speed from 45 ms of qualified rear-axle positions."""
        duration = .045
        start = sample.t-duration
        with self.lock:
            points = self.points
            if self.latest is not sample or not points or points[-1][0] != sample.t or points[0][0] > start:
                return None
            index = bisect_right(points, start, key=lambda point: point[0])
            a, b = points[index-1], points[index]
            if any(points[i][0]-points[i-1][0] > .025 for i in range(index,len(points))):
                return None
            fraction = (start-a[0])/(b[0]-a[0])
            x = a[1]+fraction*(b[1]-a[1])
            y = a[2]+fraction*(b[2]-a[2])
            heading = a[3]+fraction*math.remainder(b[3]-a[3], 2*math.pi)
        heading += .5*math.remainder(math.radians(sample.h)-heading, 2*math.pi)
        return ((sample.x-x)*math.cos(heading)+(sample.y-y)*math.sin(heading))/duration

    def extend(self, snap, now):
        if not snap:
            return snap
        with self.lock:
            quality = snap.get("translation_quality") or {}
            if snap["last_source"] < self.fault_t and (
                quality.get("translation_used") or not quality.get("map_backed_translation")
                or self.latest is None or self.latest.otos_status_raw & 0x80
            ):
                return self.pending_handoff(snap, now, quality)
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

    def pending_handoff(self, snap, now, quality):
        """Use the released velocity and live gyro until fusion acknowledges a soft fault."""
        sample = self.latest
        if (not self.soft_handoff or self.suspect_since is None or sample is None
                or not quality.get("translation_used") or not quality.get("map_backed_translation")
                or not 0 <= now-self.suspect_since <= self.handoff_s
                or not 0 <= now-sample.t <= .025
                or sample.otos_status_raw & 0xC2):
            raise ValueError("waiting for fusion to process OTOS fault")
        row = list(snap.get("navigation_row", snap["row"]))
        dt = now-row[0]
        if not 0 <= dt <= self.handoff_s:
            raise ValueError("waiting for fusion to process OTOS fault")
        # Account for unobserved acceleration over this short extrapolation.
        sigma = snap["xy_sigma_m"] + .20*dt + .75*dt**2
        reason = map_backed_health(now, snap["last_map"], sigma, snap["map_support"],
                                   received_age_limit=quality.get("bridge_received_age_limit_s") or .12)
        if reason:
            raise ValueError(reason)
        yaw_rate = math.radians(sample.vh)
        yaw_delta = .5*(row[6]+yaw_rate)*dt
        c, s = math.cos(.5*yaw_delta), math.sin(.5*yaw_delta)
        vx, vy = row[4:6]
        row[:7] = (now, row[1]+dt*(c*vx-s*vy), row[2]+dt*(s*vx+c*vy),
                   math.remainder(row[3]+yaw_delta, 2*math.pi),
                   math.cos(yaw_delta)*vx-math.sin(yaw_delta)*vy,
                   math.sin(yaw_delta)*vx+math.cos(yaw_delta)*vy, yaw_rate)
        return dict(snap, row=row, navigation_row=row, xy_sigma_m=sigma, pending_otos_handoff=True)
