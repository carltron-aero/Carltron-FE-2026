"""A planar range scanner and causal wall-aided odometry for Mission Lab."""
from collections import deque
import heapq
import math

import numpy as np
from optics import wall_ranges
from approach_reveal import ApproachReveal


def rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def ray_box(origin, rays, lower, upper):
    parallel = abs(rays) < 1e-12
    delta_low, delta_high = lower - origin, upper - origin
    inverse = 1 / np.where(parallel, 1., rays)
    a, b = delta_low * inverse, delta_high * inverse
    near = np.max(np.where(parallel, -np.inf, np.minimum(a, b)), axis=1)
    far = np.min(np.where(parallel, np.inf, np.maximum(a, b)), axis=1)
    bypass = np.any(parallel & ((delta_low > 0) | (delta_high < 0)), axis=1)
    return np.where((near > .015) & (far >= near) & ~bypass, near, np.inf)


BAY_WALLS = [(np.array([.135, -1.5]), np.array([.155, -1.3])),
             (np.array([.50, -1.5]), np.array([.52, -1.3]))]


def ray_scan(car, bearings, pillars):
    mount = np.array([.0975, 0.])
    r = rotation(car[2])
    origin = car[:2] + r @ mount
    rays = np.column_stack((np.cos(bearings), np.sin(bearings))) @ r.T
    distance = wall_ranges(origin + 1.5, rays)
    for low, high in BAY_WALLS:
        distance = np.minimum(distance, ray_box(origin, rays, low, high))
    for pillar in pillars:
        centre = np.array([pillar["x"], pillar["y"]])
        half = np.array([pillar.get("width_m",.05),pillar.get("depth_m",.05)])/2
        distance = np.minimum(distance, ray_box(origin, rays, centre-half, centre+half))
    return distance


def contact(car, outline, pillars):
    """Return first overlapping solid at this pose of the measured chassis outline."""
    hull=outline@rotation(car[2]).T+car[:2]
    if np.max(abs(hull))>=1.5:return "outer wall"
    lo,hi=hull.min(axis=0),hull.max(axis=0)
    boxes=[("inner wall",[-.5,-.5],[.5,.5])]
    boxes.extend(("parking wall",a,b) for a,b in BAY_WALLS)
    for p in pillars:
        centre=np.array([p["x"],p["y"]])
        half=np.array([p.get("width_m",.05),p.get("depth_m",.05)])/2
        boxes.append((p["id"],centre-half,centre+half))
    edges=np.roll(hull,-1,axis=0)-hull
    for label,a,b in boxes:
        if np.any(hi<a) or np.any(lo>b):continue
        x0,y0=a;x1,y1=b
        box=np.array([[x0,y0],[x1,y0],[x1,y1],[x0,y1]])
        axes=np.column_stack((-edges[:,1],edges[:,0]))
        A,B=hull@axes.T,box@axes.T
        if not np.any((A.max(axis=0)<B.min(axis=0))|(B.max(axis=0)<A.min(axis=0))):return label
    return None


def wall_fit(initial, points):
    """Fit only near-map returns. No knowledge of which rays hit a pillar."""
    state = initial.copy()
    low = np.array([-1.5, -1.5, -.5, -.5, -1.5, -1.5, -.5, -.5])
    high = -low
    value = np.array([-1.5, 1.5, -.5, .5, -1.5, 1.5, -.5, .5])
    axis = np.repeat([0, 1], 4)
    for _ in range(4):
        rotated = points @ rotation(state[2]).T
        xy = rotated + state[:2]
        residual = xy[:, axis] - value
        mask = (xy[:, 1-axis] > low+.055) & (xy[:, 1-axis] < high-.055)
        association = np.argmin(np.where(mask, abs(residual), np.inf), axis=1)
        d = residual[np.arange(len(points)), association]
        keep = mask[np.arange(len(points)), association] & (abs(d) < .045)
        a = axis[association[keep]]
        if min(np.count_nonzero(a == 0), np.count_nonzero(a == 1)) < 12:
            return None
        j = np.column_stack((a==0, a==1, np.where(a==0, -rotated[keep,1], rotated[keep,0])))
        correction, _, rank, singular = np.linalg.lstsq(j, -d[keep], rcond=None)
        if rank != 3 or singular[-1] < 1.: return None
        state += np.clip(correction, [-.02,-.02,-.035],[.02,.02,.035])
    return state


class RangeOdometry:
    """Inject body-relative drift, then correct at each scan's acquisition time."""
    def __init__(self, config):
        self.config = config
        self.rng = np.random.default_rng(int(config.get("seed", 0)))
        self.bearings = np.linspace(-np.pi, np.pi, 1080, endpoint=False)
        self.body_points = np.column_stack((np.cos(self.bearings), np.sin(self.bearings)))
        self.last = self.state = None
        self.ready = []
        self.scan = None
        self.sequence = 0
        self.use_count = 0
        self.accept_count = 0
        self.capture_count = 0
        self.events = []
        self.odometry = np.zeros(3)
        self.diagnostics = []
        self.latest_ranges = None
        self.accepted_midpoint = None
        self.schedule = None
        self.recorded_missing = 0
        self.superseded = 0
        self.accepted_ages = []
        self.variant = config.get("pillarMatrix")
        self.lidar_reveal = ApproachReveal((self.variant or {}).get("lidarRevealLeadM"),config.get("direction","COUNTER"))
        self.pillar_profile = None
        self.pillar_returns = []
        self.lidar_disturbance = None
        self.disturbed_scans = []
        if self.variant is not None:
            from pillar_profile import PillarProfile
            self.pillar_profile = PillarProfile(**self.variant["profile"])
            if self.variant.get("lidarFault") is not None:
                from lidar_disturbance import LidarDisturbance
                self.lidar_disturbance = LidarDisturbance(**self.variant["lidarFault"])
        if config.get("scanTiming"):
            self.schedule = RecordedScanTiming(config["scanTiming"])

    def capture(self, t, ready_tick, car, pillars):
        self.capture_count += 1
        if ready_tick is None:
            self.recorded_missing += 1
            return
        yaw_offset = math.radians(self.config.get("sensorYawOffsetDeg", 0.))
        own_target = self.variant is not None and self.variant.get("targetKind")!="existing"
        background = pillars if not own_target else [
            p for p in pillars if p["id"] != self.config["slot"]]
        ranges = ray_scan(car, self.bearings+yaw_offset, background)
        ranges += self.config.get("rangeOffsetM", 0.)
        ranges += self.rng.normal(0, self.config.get("scanNoiseM", .003), len(self.bearings))
        ranges[self.rng.random(len(ranges)) < self.config.get("dropBeamFraction", .015)] = np.nan
        origin = car[:2] + rotation(car[2]) @ [.0975,0.]
        if self.lidar_disturbance is not None:
            changed,wall = self.lidar_disturbance.apply(origin,self.bearings+yaw_offset+car[2],self.bearings,ranges)
            self.disturbed_scans.append([round(t,3),int(wall.sum()),
                                         int(np.count_nonzero(np.isfinite(ranges)&(changed!=ranges)))])
            ranges = changed
        valid = np.isfinite(ranges) & (ranges > .06)
        local = self.body_points[valid] * ranges[valid,None] + [.0975,0.]
        detector = local
        target = next((p for p in pillars if p["id"]==self.config["slot"]),None) if own_target else None
        if target and self.lidar_reveal.observe(t,car,target) and t>=self.variant["lidarOnsetS"]:
            from virtual_field import insert_scan
            augmented, added = insert_scan(origin, self.bearings+yaw_offset+car[2], ranges,
                                           [target], profile=self.pillar_profile, capture=self.capture_count)
            valid = np.isfinite(augmented) & (augmented > .06)
            detector = self.body_points[valid] * augmented[valid,None] + [.0975,0.]
            self.pillar_returns.append([round(t, 3), int(added.sum())])
        heapq.heappush(self.ready, (ready_tick, t, self.odometry.copy(), local, detector, ranges))

    def step(self, t, car, pillars):
        if self.state is None:
            self.state = car.copy()
            self.odometry = car.copy()
        else:
            distance = rotation(-self.last[2]) @ (car[:2] - self.last[:2])
            delta = angle_diff(car[2], self.last[2])
            scale = self.config.get("odometryScale", 1.012)
            drift = math.radians(self.config.get("gyroBiasDegS", .6))*.01
            for state in (self.state, self.odometry):
                state[:2] += rotation(state[2]) @ (scale*distance)
                state[2] += delta + drift
        self.last = car.copy()
        tick = round(t*100)
        if self.schedule:
            for midpoint, delivery_tick in self.schedule.due(tick):
                self.capture(midpoint, delivery_tick, car, pillars)
        elif tick % 7 == 0:
            self.capture(t, tick + round(self.config.get("lidarLatencyS", .05)*100), car, pillars)
        while self.ready and self.ready[0][0] <= tick:
            _, stamp, sampled_odom, local, detector, ranges = heapq.heappop(self.ready)
            if self.scan is not None and stamp <= self.scan[1]:
                self.superseded += 1
                continue
            self.sequence += 1
            # Move the prediction back to acquisition, align against map,
            # then replay the same relative odometry to the current tick.
            delta_yaw = angle_diff(self.odometry[2],sampled_odom[2])
            travel = rotation(-sampled_odom[2]) @ (self.odometry[:2]-sampled_odom[:2])
            sample_yaw = self.state[2] - delta_yaw
            predicted = np.r_[self.state[:2] - rotation(sample_yaw)@travel, sample_yaw]
            fit = None if self.config.get("disableWallUpdates") else wall_fit(predicted,local[::3])
            self.use_count += 1
            self.accept_count += fit is not None
            if fit is not None:
                self.accepted_midpoint = stamp
            if fit is None: fit = predicted
            self.state = np.r_[fit[:2] + rotation(fit[2])@travel,fit[2]+delta_yaw]
            self.scan = (detector @ rotation(fit[2]).T + fit[:2], stamp)
            self.latest_ranges = ranges
        if self.config.get("measureScanTiming") and self.accepted_midpoint is not None:
            self.accepted_ages.append(1000*(t-self.accepted_midpoint))
        if tick % 5 == 0:
            self.diagnostics.append([round(t,3),*self.state.tolist(),*self.odometry.tolist(),
                                     round(1000*(t-self.scan[1]),1) if self.scan else -1])
        if tick % 20 == 0 and self.latest_ranges is not None:
            self.events.append([round(t,3),[round(float(v)*1000) if np.isfinite(v) else None
                                            for v in self.latest_ranges[::4]]])
        return self.state

    def timing_summary(self):
        ages = np.asarray(self.accepted_ages)
        return {
            "captured": self.capture_count,
            "delivered": self.use_count,
            "acceptedWallFits": self.accept_count,
            "recordedWithoutApply": self.recorded_missing,
            "supersededAtDelivery": self.superseded,
            "extrapolatedScans": self.schedule.extrapolated if self.schedule else 0,
            "ticksWithAcceptedFit": len(ages),
            "medianAgeMs": float(np.median(ages)) if len(ages) else None,
            "p95AgeMs": float(np.percentile(ages, 95)) if len(ages) else None,
            "maximumAgeMs": float(max(ages)) if len(ages) else None,
            "atLeast200Ms": int(np.count_nonzero(ages>=200)),
            "atLeast300Ms": int(np.count_nonzero(ages>=300)),
        }


class RecordedScanTiming:
    """Replay acquisition and delivery epochs on the discrete mission clock."""

    def __init__(self, profile):
        self.scans = deque()
        self.extrapolated = 0
        source = profile["scans"]
        previous = -1
        for midpoint, delivery in source:
            if not math.isfinite(midpoint) or not 0 <= midpoint or midpoint <= previous:
                raise ValueError("Scan midpoints must be finite and strictly increasing.")
            if delivery is not None and (not math.isfinite(delivery) or delivery < midpoint):
                raise ValueError("Scan delivery cannot precede acquisition.")
            self.scans.append((midpoint, delivery))
            previous = midpoint
        self.tail_period = profile["tailPeriodS"]
        self.tail_delay = profile["tailDelayS"]
        if not source or not math.isfinite(self.tail_period) or not .01 <= self.tail_period:
            raise ValueError("The recording needs a valid scan period.")
        if not math.isfinite(self.tail_delay) or self.tail_delay < 0:
            raise ValueError("The tail delay must be nonnegative.")
        self.next_tail = previous + self.tail_period

    def due(self, tick):
        # Use the first solver tick at or after the acquisition and delivery.
        while self.scans and math.ceil(100*self.scans[0][0] - 1e-8) <= tick:
            midpoint, delivery = self.scans.popleft()
            yield midpoint, None if delivery is None else math.ceil(100*delivery - 1e-8)
        while math.ceil(100*self.next_tail - 1e-8) <= tick:
            midpoint = self.next_tail
            self.next_tail += self.tail_period
            self.extrapolated += 1
            yield midpoint, math.ceil(100*(midpoint + self.tail_delay) - 1e-8)
