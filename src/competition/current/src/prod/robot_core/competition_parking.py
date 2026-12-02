"""The obstacle-race parking maneuver, in the competition field frame."""

from bisect import bisect_left
from collections import deque
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

if __package__:
    from .navigation_steering import SteeringPath, steering_from_curvature
else:
    from navigation_steering import SteeringPath, steering_from_curvature

if __package__:
    from .parking_control import (BAY_PULLOUT_ACCEL_MPS2, BAY_PULLOUT_MAX_MPS, BAY_PULLOUT_START_MPS,
                                  ParkingDutyController, arc_brake_lead, fast_reverse_entry_brake_lead,
                                  final_arc_brake_lead, reverse_staging_trim_stop_lead, staging_speed_cap,
                                  staging_stop_lead, trim_stop_lead)
else:
    from parking_control import (BAY_PULLOUT_ACCEL_MPS2, BAY_PULLOUT_MAX_MPS, BAY_PULLOUT_START_MPS,
                                 ParkingDutyController, arc_brake_lead, fast_reverse_entry_brake_lead,
                                 final_arc_brake_lead, reverse_staging_trim_stop_lead, staging_speed_cap,
                                 staging_stop_lead, trim_stop_lead)

FIELD_HALF = 1.5
BAY_DEPTH = 0.200
BODY_LENGTH = 0.2303
DEFAULT_GAP = 0.345
WALL_STOP = 0.015
PARKING_TRIM_SPEED_MPS = .15
PARKING_FINAL_OTOS_MAX_S = 3.5
PARKING_FINAL_OTOS_MAX_DISPLACEMENT_M = .23
MIN_ENTRY_LANE = 0.40
BAY_LAUNCH_MAX_TRAVEL = .46
BAY_LAUNCH_MAX_OTOS_AGE = .050
BAY_PROGRESS_TIMEOUT_S = 2.5
BAY_REVERSE_BREAKAWAY_S = .75
BAY_REVERSE_TRAVEL_S = 1.10
BAY_REVERSE_PROGRESS_S = .40
BAY_REVERSE_SETTLE_S = 1.0
BAY_RETRY_BREAKAWAY_M = .005
BAY_FORWARD_RETRY_BREAKAWAY_S = .85
BAY_FORWARD_RETRY_PROGRESS_S = .85
BAY_FORWARD_RETRY_TIMEOUT_S = 3.0
BAY_OBSERVATION_DEG = 60.
BAY_OBSERVATION_WAIT_S = 1.
BAY_PURSUIT_FRONT_MARGIN_M = .045
BODY = tuple(map(tuple, json.loads(Path(__file__).with_name("parking_body.json").read_text())))
# v35–v37, at normalized steering +/−0.80, with the measured endpoint bias.
RADII = {1: 0.109576, -1: 0.107861}
BIAS = {1: (-0.005176, 0.006218), -1: (-0.002539, -0.008418)}


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class Position:
    x: float
    y: float
    yaw: float

    def along(self, point):
        return (point.x - self.x) * math.cos(self.yaw) + (point.y - self.y) * math.sin(self.yaw)


@dataclass(frozen=True)
class Motion:
    start: Position
    distance: float
    gear: int
    steer: float = 0.0
    turn_fraction: float = 1.0

    @property
    def curvature(self):
        return -math.copysign(self.turn_fraction / RADII[1 if self.steer > 0.0 else -1], self.steer) if self.steer else 0.0

    def at(self, distance):
        travel = distance * self.gear
        p = self.start
        k = self.curvature
        if abs(k) < 1e-9:
            return Position(p.x + travel * math.cos(p.yaw), p.y + travel * math.sin(p.yaw), p.yaw)
        yaw = p.yaw + travel * k
        return Position(p.x + (math.sin(yaw) - math.sin(p.yaw)) / k,
                        p.y + (math.cos(p.yaw) - math.cos(yaw)) / k, wrap(yaw))

    @property
    def end(self):
        return self.at(self.distance)

    @classmethod
    def turn(cls, pose, yaw, gear):
        angle = wrap(yaw - pose.yaw)
        sign = 1 if angle * gear < 0 else -1
        return cls(pose, abs(angle) * RADII[sign], gear, sign * 0.80)


class BayDeparture:
    """Keep the calibrated pullout, then follow its checked route with Pure Pursuit."""

    def __init__(self, bay, start, lane_m, obstacles):
        _, _, parked = bay.targets("COUNTER", lane_m)
        if math.hypot(start.x - parked.x, start.y - parked.y) > 0.055 or abs(wrap(start.yaw)) > math.radians(12):
            raise ValueError("Rear axle is outside the checked bay start")
        pullout = Motion.turn(start, math.pi / 2, 1)
        curve = Motion.turn(pullout.end, 0.0, 1)
        straight = Motion(pullout.end, lane_m - FIELD_HALF - curve.end.y, 1)
        if straight.distance < 0.015:
            raise ValueError("Bay exit cannot reach the selected lane")
        merge = Motion.turn(straight.end, 0.0, 1)
        tail = Motion(merge.end, 0.065, 1)
        self.points = [start]
        for segment in (pullout, straight, merge, tail):
            if not bay.route_clear(segment, obstacles):
                raise ValueError("Bay exit path lacks body clearance")
            count = math.ceil(segment.distance / 0.005)
            self.points.extend(segment.at(i * segment.distance / count) for i in range(1, count + 1))
        self.goal = merge.end
        self.phase = "pullout"
        self.progress = 0
        self.bay = bay
        self.obstacles = obstacles
        distance = 0.0
        path = []
        previous = self.points[0]
        for point in self.points:
            distance += math.hypot(point.x-previous.x, point.y-previous.y)
            path.append(dict(x=point.x, y=point.y, distance_m=distance))
            previous = point
        # A short lookahead keeps the lane merge clear of the inner barrier.
        self.route = path
        self.tracking_path = None
        self.speed_mps = .16

    def command(self, pose, yaw_rate_dps=0.0):
        if self.bay.clearance(pose, self.obstacles) <= WALL_STOP:
            raise ValueError("Bay exit measured clearance")
        start = max(0, self.progress - 5)
        stop = min(len(self.points), self.progress + 31)
        nearest = min(range(start, stop), key=lambda i: math.hypot(
            pose.x - self.points[i].x, pose.y - self.points[i].y))
        point = self.points[nearest]
        if math.hypot(pose.x - point.x, pose.y - point.y) > 0.045:
            raise ValueError("Bay exit outside checked corridor")
        self.progress = max(self.progress, nearest)
        if (self.phase == "pursuit" and pose.x >= self.goal.x - 0.012 and abs(pose.y - self.goal.y) < 0.030
                and abs(wrap(pose.yaw)) < math.radians(10)):
            return None
        if self.progress >= len(self.points) - 2:
            raise ValueError("Bay exit lane alignment did not qualify")

        if self.phase == "pullout":
            lead = math.radians(min(10.0, max(2.0, .085*max(0.0, yaw_rate_dps))))
            if wrap(math.pi/2 - pose.yaw) > lead:
                return -0.80
            self.phase = "pursuit"
        self.speed_mps = .40
        offset = self.route[max(0, self.progress-2)]["distance_m"]
        route = [dict(p, distance_m=p["distance_m"]-offset) for p in self.route[max(0, self.progress-2):]]
        self.tracking_path = SteeringPath.from_navigation(dict(
            path=route, straightness_metrics={}, lookahead_distance_m=.14))
        curvature = self.tracking_path.curvature(
            SimpleNamespace(x=pose.x, y=pose.y, h=math.degrees(pose.yaw)), .045, .30)
        if curvature is None:
            raise ValueError("Bay exit pursuit outside checked corridor")
        return .80 * steering_from_curvature(curvature, .104, 40., -1.) / 40.


def usable_bay_otos(pose, now):
    return (0 <= now-pose.t <= BAY_LAUNCH_MAX_OTOS_AGE and not pose.otos_status_raw & 0xC2
            and all(map(math.isfinite, (pose.x, pose.y, pose.h, pose.vx, pose.vy, pose.vh))))


def final_arc_otos_qualified(pose, now, fault_t, reference):
    start, x, y, heading = reference
    return (usable_bay_otos(pose, now) and fault_t <= start
            and 0 <= pose.t - start <= PARKING_FINAL_OTOS_MAX_S
            and math.hypot(pose.x - x, pose.y - y) <= PARKING_FINAL_OTOS_MAX_DISPLACEMENT_M
            and abs(math.remainder(pose.h - heading, 360.)) <= 115.)


class ParkingDividerCorrection:
    """Track translation across the bay using two agreeing, time-aligned sweeps."""

    def __init__(self):
        self.offset_x = 0.
        self.previous = None

    def observe(self, observation, projected, now):
        midpoint = observation["midpoint"]
        x, _, heading = observation["pose"]
        error = x - FIELD_HALF - projected.x
        if not (0 <= now-midpoint <= .14 and observation["sigma_m"] <= .023
                and "bay_left" in observation["faces"] and "bay_right" in observation["faces"]
                and abs(error) <= .045
                and abs(wrap(heading-projected.yaw)) <= math.radians(3)):
            self.previous = None
            return
        previous = self.previous
        if previous is not None and midpoint <= previous[0]:
            return
        self.previous = midpoint, error
        # Form a correction from the odometry at the sweep midpoint. Retain
        # the last applied offset across gaps and limit the shift per sweep.
        if previous is not None and midpoint-previous[0] <= .16 and abs(error-previous[1]) <= .012:
            target = (error+previous[1])*.5
            self.offset_x += max(-.008, min(.008, .65*(target-self.offset_x)))


class ObstacleBayLaunch:
    """Depart a positively identified bay on short-range rear-axle odometry."""

    def __init__(self, bay, start, direction):
        self.bay = bay
        self.start = start
        self.forward_steer = .80 if direction == "CLOCK" else -.80
        self.exit_heading = math.pi/2
        self.pullout_deg = int(BAY_OBSERVATION_DEG)
        self.departure_sign = None
        self.departure_lane_m = None
        self.departure_gate_pending = False
        self.departure_corridor_clear = False
        self.observation_t = None
        self.observation_done = False
        self.departure_path = None
        self.progress_pose = start
        self.progress_t = None
        self.forward_started_t = None
        self.previous = start
        self.travel = 0.
        self.retries = 0
        self.phase = "turning"
        self.reason = "ok"
        self.rest_since = None
        self.reverse_start = 0.
        self.reverse_target = 0.
        self.reverse_started_t = None
        self.reverse_origin = None
        self.reverse_motion_t = None
        self.reverse_progress_t = None
        self.reverse_progress_m = 0.
        self.reverse_brake_t = None
        self.retry_forward_origin = None
        self.retry_forward_t = None
        self.retry_forward_moving = False
        self.reverse_for_observation = False
        self.reverse_steer = -self.forward_steer
        self.first_map_t = None
        self.map_shift = (0., 0., 0.)
        self.last_registration = None
        self.last_registration_t = None
        self.bay_pose_sequence = 0
        self.bay_pose_sigma_m = None
        self.rest_fits = deque(maxlen=5)
        target = math.pi if direction == "CLOCK" else 0.
        left, right, outer, mouth = bay.margins(start)
        # A bay observation can place a near-touching outline a little inside
        # a face. Reject implausible seeds and let the forward forecast decide
        # whether a plausible close placement is opening or closing the gap.
        if min(left, right, outer) < -.015 or mouth < -.010 or abs(wrap(start.yaw-target)) > .10:
            self.phase = "hold"
            self.reason = "bay_start_outline_unqualified"

    def clear_of_bay(self, pose):
        return (self.outline_clear_of_bay(pose)
                and abs(wrap(pose.yaw-self.exit_heading)) <= math.radians(14))

    def outline_clear_of_bay(self, pose):
        return all(y >= self.bay.depth-FIELD_HALF+.012 for _, y in self.bay.outline(pose))

    def can_consider_departure_sign(self):
        return self.departure_sign is None and (
            self.phase in ("turning", "observing", "pursuit")
            or (self.phase == "hold" and self.reason == "bay_first_sign_unresolved"))

    def turned_degrees(self, pose):
        return -math.copysign(1., self.forward_steer)*math.degrees(wrap(pose.yaw-self.start.yaw))

    def ready_for_navigation(self, pose):
        return self.phase == "pursuit" or (
            self.phase == "turning" and (self.departure_sign is not None or self.departure_corridor_clear)
            and self.turned_degrees(pose) >= self.pullout_deg)

    def consider_departure_sign(self, first_sign):
        if first_sign is not None and self.can_consider_departure_sign():
            self.departure_sign = first_sign['id']
            self.departure_lane_m = first_sign.get('departure_lane_m')
            if (self.phase != "pursuit" and first_sign.get('departure_at_first_gate')
                    and self.departure_lane_m is not None and self.departure_lane_m >= .79):
                self.pullout_deg = 90

    def update_departure_view(self, sign, *, gate_pending, corridor_clear):
        if not self.can_consider_departure_sign():
            return
        self.departure_gate_pending = gate_pending
        self.departure_corridor_clear = corridor_clear
        self.consider_departure_sign(sign)
        if self.phase == "hold" and (self.departure_sign is not None or corridor_clear):
            self.phase, self.reason = "observing", "bay_first_sign_observation"
            self.observation_t = self.rest_since = None

    def _start_departure_pursuit(self, start):
        sign = 1 if self.forward_steer > 0. else -1
        front = 0 if sign > 0 else 1
        remaining_turn = max(0., -sign*wrap(math.pi/2-start.yaw))
        for extra in (0., 5., 10., 20., 30.):
            change = min(remaining_turn, math.radians(extra))
            bend = Motion(start, change*RADII[sign], 1, self.forward_steer)
            mouth = self.bay.depth-FIELD_HALF+.018
            end = bend.end
            needed = (mouth-min(y for _,y in self.bay.outline(end)))/math.sin(end.yaw)
            straight = Motion(end, max(0., needed)+.07, 1)
            points = [dict(x=start.x, y=start.y, distance_m=0.)]
            distance = 0.
            safe = True
            for segment in (bend, straight):
                count = math.ceil(segment.distance/.005)
                for i in range(1, count+1):
                    offset = segment.distance*i/count
                    pose = segment.at(offset)
                    gaps = self.bay.divider_clearances(pose)
                    if min(gaps[front]-BAY_PURSUIT_FRONT_MARGIN_M, gaps[1-front]+.004,
                           self.bay.margins(pose)[2]-WALL_STOP) <= 0.:
                        safe = False
                        break
                    points.append(dict(x=pose.x, y=pose.y, distance_m=distance+offset))
                if not safe:
                    break
                distance += segment.distance
            if safe:
                self.exit_heading = end.yaw
                self.departure_path = SteeringPath.from_navigation(dict(
                    path=points, straightness_metrics={}, lookahead_distance_m=.075))
                self.phase, self.reason = "pursuit", "ok"
                return True
        return False

    def agrees_with_map(self, pose, fused, *, require_clear=True):
        return ((not require_clear or self.clear_of_bay(pose)) and 0 <= fused.map_age_s <= .16
                and math.hypot(fused.x-pose.x, fused.y-pose.y) <= .045
                and abs(wrap(math.radians(fused.h)-pose.yaw)) <= math.radians(7))

    def map_handoff_ready(self, pose, fused, now, *, require_clear=True):
        if fused is None or not self.agrees_with_map(pose, fused, require_clear=require_clear):
            self.first_map_t = None
            return False
        stamp = now-fused.map_age_s
        if self.first_map_t is not None and .030 <= stamp-self.first_map_t <= .20:
            return True
        if self.first_map_t is None or stamp-self.first_map_t > .20:
            self.first_map_t = stamp
        return False

    def refine_from_map(self, local, fused, now, *, sigma_m=None):
        """Release small corrections after two distinct, consistent map updates."""
        if fused is None or not 0 <= fused.map_age_s <= .16:
            return
        stamp = now-fused.map_age_s
        dx, dy = fused.x-local.x, fused.y-local.y
        dh = wrap(math.radians(fused.h)-local.yaw)
        if self.last_registration_t is not None and stamp-self.last_registration_t < .025:
            return
        previous, previous_stamp = self.last_registration, self.last_registration_t
        self.last_registration_t = stamp
        if not (math.hypot(dx, dy) <= .085 and abs(dh) <= math.radians(10)):
            self.last_registration = None
            return
        self.last_registration = dx, dy, dh
        if (previous is None or stamp-previous_stamp > .18
                or math.hypot(dx-previous[0], dy-previous[1]) > .015
                or abs(wrap(dh-previous[2])) > math.radians(2)):
            return
        x, y, yaw = self.map_shift
        cx, cy = (dx+previous[0])*.5-x, (dy+previous[1])*.5-y
        gain = 0. if sigma_m is None else min(1., max(0., (.025-sigma_m)/.015))
        yaw_step = math.radians(.35+.20*gain)
        position_step = .002+.003*gain
        turn = max(-yaw_step, min(yaw_step, (dh+previous[2])*.5-yaw))
        scale = position_step/max(position_step, math.hypot(cx, cy))
        self.map_shift = x+cx*scale, y+cy*scale, yaw+turn
        self.bay_pose_sigma_m = sigma_m

    def corrected(self, pose):
        dx, dy, dh = self.map_shift
        return Position(pose.x+dx, pose.y+dy, wrap(pose.yaw+dh))

    def settled_map_handoff_ready(self, fit, mapped, brake_since, now):
        """Reacquire in the departure corridor while stopped on the brake."""
        if brake_since is None or fit is None or mapped is None:
            self.rest_fits.clear()
            return False
        stamp, (x, y, heading), *_ = fit
        if stamp < brake_since+.25 or not 0 <= now-stamp <= .16:
            self.rest_fits.clear()
            return False
        if self.rest_fits and stamp <= self.rest_fits[-1][0]:
            return False
        pose = Position(x-FIELD_HALF, y-FIELD_HALF, heading)
        left, right = self.bay.center-self.bay.gap/2, self.bay.center+self.bay.gap/2
        if (not self.clear_of_bay(pose) or not left-.03 <= pose.x <= right+.03
                or math.hypot(pose.x-self.start.x, pose.y-self.start.y) > BAY_LAUNCH_MAX_TRAVEL
                or self.bay.clearance(pose, ()) <= .020
                or not self.agrees_with_map(pose, mapped)):
            self.rest_fits.clear()
            return False
        if any(stamp-t <= .35 and (math.hypot(p.x-pose.x, p.y-pose.y) > .012
                or abs(wrap(p.yaw-pose.yaw)) > math.radians(1)) for t,p in self.rest_fits):
            self.rest_fits.clear()
        self.rest_fits.append((stamp, pose))
        return len(self.rest_fits) == 5 and .23 <= stamp-self.rest_fits[0][0] <= .35

    def _rested(self, now, speed, yaw_rate):
        if speed > .025 or abs(yaw_rate) > 8.:
            self.rest_since = None
            return False
        if self.rest_since is None:
            self.rest_since = now
        return now-self.rest_since >= .14

    def _stop_forward_attempt(self, reason):
        self.phase = "brake_for_reverse" if self.retries < 2 else "hold"
        self.reason = reason
        self.rest_since = self.forward_started_t = None
        self.retry_forward_t = None
        self.reverse_for_observation = False
        return 0., 0.

    def step(self, pose, now, speed, yaw_rate, *, measured=None):
        measured = pose if measured is None else measured
        increment = math.hypot(measured.x-self.previous.x, measured.y-self.previous.y)
        self.previous = measured
        self.travel += increment
        if increment > .04:
            self.phase, self.reason = "hold", "bay_otos_displacement_jump"
        if self.phase == "hold":
            return 0., 0.
        if self.phase in ("turning", "pursuit"):
            if self.retry_forward_t is not None:
                elapsed = now-self.retry_forward_t
                self.retry_forward_moving |= self.retry_forward_origin.along(measured) >= BAY_RETRY_BREAKAWAY_M
                if not self.retry_forward_moving and elapsed >= BAY_FORWARD_RETRY_BREAKAWAY_S:
                    return self._stop_forward_attempt("bay_forward_retry_breakaway")
                if elapsed >= BAY_FORWARD_RETRY_TIMEOUT_S:
                    return self._stop_forward_attempt("bay_forward_retry_timeout")
            old = self.progress_pose
            if (self.progress_t is None or math.hypot(measured.x-old.x, measured.y-old.y) >= .015
                    or abs(wrap(measured.yaw-old.yaw)) >= math.radians(6.)):
                self.progress_pose, self.progress_t = measured, now
            elif now-self.progress_t >= (BAY_PROGRESS_TIMEOUT_S if self.retry_forward_t is None
                                          else BAY_FORWARD_RETRY_PROGRESS_S):
                return self._stop_forward_attempt("bay_travel_stall")
        else:
            self.progress_t = None
        # All starting-section signs are at the 600 mm row. Keep the
        # complete nose short of that row until the map and detector take over.
        if self.travel >= BAY_LAUNCH_MAX_TRAVEL-.020 or max(y for _, y in self.bay.outline(pose)) >= -1.5+.53:
            self.phase, self.reason = "wait_for_map", "bay_launch_wait_for_map"
        if self.phase == "wait_for_map":
            return 0., 0.

        if self.phase == "brake_for_reverse":
            if self._rested(now, speed, yaw_rate):
                recovery = None
                if self.retries < 2:
                    preferred = self.forward_steer if self.reverse_for_observation else -self.forward_steer
                    recovery = next(((distance, steer) for steer in (preferred, 0., -preferred)
                                     for distance in (.055, .045, .040, .035, .030)
                                     if self.bay.route_clear(Motion(pose, distance, -1, steer), ())), None)
                if recovery is None:
                    self.phase = "hold"
                    self.reason = ("bay_first_sign_unresolved" if self.reverse_for_observation
                                   else "bay_reverse_clearance_unavailable")
                else:
                    room, self.reverse_steer = recovery
                    self.reverse_target = min(.038, room-.016)
                    self.phase = "reverse_steering"
                    self.rest_since = now
            return 0., 0.
        reverse_steer = self.reverse_steer
        if self.phase == "reverse_steering":
            if now-self.rest_since < .16:
                return 0., reverse_steer
            self.phase = "reverse"
            self.retries += 1
            self.reverse_start = self.travel
            self.reverse_started_t = now
            self.reverse_origin = measured
            self.reverse_motion_t = None
            self.reverse_progress_t = now
            self.reverse_progress_m = 0.
        if self.phase == "reverse":
            progress = self.travel-self.reverse_start
            reverse = Motion(pose, .014, -1, reverse_steer)
            if progress >= self.reverse_target or not self.bay.route_clear(reverse, ()):
                self.phase = "brake_for_retry"
                self.reverse_brake_t = now
                self.rest_since = None
                return 0., reverse_steer
            backwards = -self.reverse_origin.along(measured)
            if self.reverse_motion_t is None and backwards >= BAY_RETRY_BREAKAWAY_M:
                self.reverse_motion_t = now
                self.reverse_progress_t, self.reverse_progress_m = now, backwards
            if self.reverse_motion_t is None:
                timeout = now-self.reverse_started_t >= BAY_REVERSE_BREAKAWAY_S
            else:
                if backwards-self.reverse_progress_m >= .003:
                    self.reverse_progress_t, self.reverse_progress_m = now, backwards
                timeout = (now-self.reverse_motion_t >= BAY_REVERSE_TRAVEL_S
                           or now-self.reverse_progress_t >= BAY_REVERSE_PROGRESS_S)
            if timeout:
                self.phase = "hold"
                self.reason = "bay_first_sign_unresolved" if self.reverse_for_observation else "bay_reverse_stall"
                return 0., 0.
            return -.10, reverse_steer
        if self.phase == "brake_for_retry":
            if not self._rested(now, speed, yaw_rate):
                if now-self.reverse_brake_t >= BAY_REVERSE_SETTLE_S:
                    self.phase, self.reason = "hold", "bay_reverse_settle_timeout"
                    return 0., 0.
                return 0., reverse_steer
            self.phase, self.reason = "turning", "ok"
            self.departure_path = None
            self.forward_started_t = self.progress_t = self.rest_since = None
            self.retry_forward_origin, self.retry_forward_t = measured, now
            self.retry_forward_moving = False
            if self.reverse_for_observation:
                self.observation_done = False
                self.observation_t = None
                self.reverse_for_observation = False

        resume_observation = self.phase == "observing"
        if resume_observation:
            if not self._rested(now, speed, yaw_rate):
                return 0., self.forward_steer
            if self.observation_t is None:
                self.observation_t = now
            if self.departure_sign is None and not self.departure_corridor_clear:
                if now-self.observation_t < BAY_OBSERVATION_WAIT_S:
                    return 0., self.forward_steer
                if self.departure_gate_pending:
                    self.phase = "brake_for_reverse" if self.retries < 2 else "hold"
                    self.reason = "bay_first_sign_unresolved"
                    self.reverse_for_observation = True
                    self.rest_since = self.forward_started_t = None
                    return 0., self.forward_steer
            self.observation_done = True
            self.phase, self.reason = "turning", "ok"
            self.forward_started_t = None

        if self.forward_started_t is None:
            self.forward_started_t = now
        target = min(BAY_PULLOUT_MAX_MPS, BAY_PULLOUT_START_MPS
                     + BAY_PULLOUT_ACCEL_MPS2*(now-self.forward_started_t))
        steer = self.forward_steer
        if self.phase == "turning":
            turned = self.turned_degrees(pose)
            lead = min(4., .04*abs(yaw_rate))
            if self.departure_sign is None and not self.departure_corridor_clear and not self.observation_done:
                if turned >= BAY_OBSERVATION_DEG-lead:
                    self.phase, self.reason = "observing", "bay_first_sign_observation"
                    self.rest_since = self.observation_t = None
                    return 0., steer
                if turned >= BAY_OBSERVATION_DEG-12.:
                    target = min(target, .12)
            reached_turn = turned >= self.pullout_deg or (resume_observation and self.pullout_deg == BAY_OBSERVATION_DEG)
            if reached_turn and not self._start_departure_pursuit(pose):
                self.phase, self.reason = "brake_for_reverse", "bay_pursuit_clearance"
                self.rest_since = self.forward_started_t = None
                return 0., steer
        if self.phase == "pursuit":
            curvature = self.departure_path.curvature(
                SimpleNamespace(x=pose.x, y=pose.y, h=math.degrees(pose.yaw)), .035, .25)
            if curvature is None:
                self.phase, self.reason = "hold", "bay_pursuit_outside_route"
                return 0., 0.
            steer = .80 * steering_from_curvature(curvature, .104, 40., -1.) / 40.
            if steer*self.forward_steer < 0. and not self.outline_clear_of_bay(pose):
                steer = 0.
            if self.departure_sign is None and not self.departure_corridor_clear:
                target = min(target, .16)
        # A close starting face may be left behind. Check the entire outline
        # over the forecast, since steering can swing a rear corner into it.
        front = 0 if self.forward_steer > 0 else 1
        forecast = Motion(pose, max(.022, max(speed, target)*.14), 1, steer, abs(steer)/.80)
        divider_left, divider_right, outer = zip(*(
            (*self.bay.divider_clearances(sample), self.bay.margins(sample)[2])
            for sample in (forecast.at(forecast.distance * index / 4) for index in range(5))))
        leading, trailing = (divider_left, divider_right) if front == 0 else (divider_right, divider_left)

        def closing_below_limit(gaps, limit):
            if min(gaps) > limit:
                return False
            separating = gaps[-1] > gaps[0] and all(
                after >= before - .0001 for before, after in zip(gaps, gaps[1:]))
            return not separating

        if closing_below_limit(leading, .025) or closing_below_limit(outer, WALL_STOP):
            self.phase, self.reason = "brake_for_reverse", "bay_front_clearance"
            self.rest_since = None
            self.forward_started_t = None
            return 0., steer
        if closing_below_limit(trailing, -.004):
            self.phase, self.reason = "hold", "bay_rear_divider_overlap"
            return 0., 0.
        return target, steer


class StagingPath:
    """Curvature-checked Hermite connector and the pilot's terminal-tangent pursuit."""

    steer = 0.0

    def __init__(self, start, goal, gear):
        length = math.hypot(goal.x - start.x, goal.y - start.y)
        if length < 0.015 or gear * start.along(goal) <= 0.010:
            raise ValueError("Short staging connector")
        self.start, self.end, self.gear = start, goal, gear
        self.points, self.lengths = [], [0.0]
        tangents = [(gear * length * math.cos(p.yaw), gear * length * math.sin(p.yaw)) for p in (start, goal)]
        intervals = max(20, math.ceil(length / 0.008))
        for i in range(intervals + 1):
            t = i / intervals
            xy, d, dd = [], [], []
            for a, b, u, v in zip((start.x, start.y), (goal.x, goal.y), *tangents, strict=True):
                quadratic, cubic = 3 * (b - a) - 2 * u - v, 2 * (a - b) + u + v
                xy.append(a + t * (u + t * (quadratic + t * cubic)))
                d.append(u + t * (2 * quadratic + 3 * t * cubic))
                dd.append(2 * quadratic + 6 * t * cubic)
            norm = math.hypot(*d)
            if norm < 1e-6 or abs(d[0]*dd[1] - d[1]*dd[0]) / norm**3 > 3.0:
                raise ValueError("Staging connector exceeds calibrated curvature")
            if self.points:
                self.lengths.append(self.lengths[-1] + math.hypot(xy[0] - self.points[-1].x, xy[1] - self.points[-1].y))
            self.points.append(Position(*xy, wrap(math.atan2(d[1], d[0]) + (math.pi if gear < 0 else 0))))
        self.distance = self.lengths[-1]

    def at(self, distance):
        index = min(len(self.lengths) - 1, max(1, bisect_left(self.lengths, distance)))
        a, b = self.points[index-1:index+1]
        fraction = (distance - self.lengths[index-1]) / (self.lengths[index] - self.lengths[index-1])
        return Position(a.x + fraction*(b.x-a.x), a.y + fraction*(b.y-a.y),
                        wrap(a.yaw + fraction*wrap(b.yaw-a.yaw)))

    def follow(self, pose, previous_progress):
        candidates = []
        for i, (a, b) in enumerate(zip(self.points, self.points[1:])):
            dx, dy = b.x - a.x, b.y - a.y
            length = self.lengths[i+1] - self.lengths[i]
            fraction = min(1.0, max(0.0, ((pose.x-a.x)*dx + (pose.y-a.y)*dy)/length**2))
            progress = self.lengths[i] + fraction*length
            if progress >= previous_progress - 0.04:
                candidates.append((math.hypot(pose.x-a.x-fraction*dx, pose.y-a.y-fraction*dy), progress))
        progress = max(previous_progress, min(candidates)[1]) if candidates else previous_progress
        lookahead = progress + 0.18
        target = (self.at(lookahead) if lookahead < self.distance else
                  Motion(self.end, lookahead-self.distance, self.gear).end)
        dx, dy = target.x - pose.x, target.y - pose.y
        lateral = -math.sin(pose.yaw)*dx + math.cos(pose.yaw)*dy
        steer = -math.degrees(math.atan2(2 * 0.104 * lateral, max(0.0025, dx*dx + dy*dy))) / 40
        return progress, max(-0.45, min(0.45, steer))


@dataclass(frozen=True)
class Bay:
    center: float
    gap: float
    depth: float = BAY_DEPTH

    @classmethod
    def from_args(cls, args):
        gap = float(getattr(args, "parking_gap_m", DEFAULT_GAP) or 1.5 * getattr(args, "robot_length_m", BODY_LENGTH))
        center = getattr(args, "parking_center_x", None)
        if center is None:
            center = getattr(args, "parking_right_x", 0.5) - gap / 2
        return cls(float(center), gap, float(getattr(args, "parking_wall_length_m", BAY_DEPTH)))

    def targets(self, direction, lane):
        sign = 1 if direction == "CLOCK" else -1
        yaw = math.pi if sign == 1 else 0.0
        radius = RADII[sign]
        forward, left = BIAS[sign]
        # The real-bay pilot uses a 70.5 mm rear-axle setback from the bay end
        # and places the axle 15 mm toward the mouth from the bay midline.
        target = Position(self.center + sign * (self.gap / 2 - 0.0705),
                          -FIELD_HALF + self.depth / 2 + 0.015, yaw)
        stage = Position(target.x - sign * radius + left, target.y + radius - forward, math.pi / 2)
        entry = Motion.turn(Position(0, 0, yaw), stage.yaw, -1).end
        stop = Position(stage.x - entry.x, -FIELD_HALF + max(MIN_ENTRY_LANE, lane), yaw)
        return stop, stage, target

    @staticmethod
    def outline(p):
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        return [(p.x + c*x - s*y, p.y + s*x + c*y) for x, y in BODY]

    def margins(self, p):
        outline = self.outline(p)
        left, right = self.center - self.gap / 2, self.center + self.gap / 2
        return (min(x for x, _ in outline) - left, right - max(x for x, _ in outline),
                min(y for _, y in outline) + FIELD_HALF,
                self.depth - FIELD_HALF - max(y for _, y in outline))

    def clearance(self, p, obstacles):
        outline = self.outline(p)
        outer = min(FIELD_HALF - max(abs(x), abs(y)) for x, y in outline)
        # Parking motion is confined to the bottom corridor.
        inner = -0.5 - max(y for _, y in outline)
        bay = min(self.divider_clearances(p, outline))
        obstacle = min((_rect_gap(outline, x - radius, x + radius, y - radius, y + radius)
                        for x, y, radius in obstacles), default=math.inf)
        return min(outer, inner, bay, obstacle)

    def divider_clearances(self, pose, outline=None):
        if outline is None:
            outline = self.outline(pose)
        left, right = self.center - self.gap / 2, self.center + self.gap / 2
        return tuple(_rect_gap(outline, lo, hi, -FIELD_HALF, self.depth-FIELD_HALF)
                     for lo, hi in ((left-.020, left), (right, right+.020)))

    def route_clear(self, motion, obstacles):
        steps = max(1, math.ceil(motion.distance / 0.008))
        return all(self.clearance(motion.at(i * motion.distance / steps), obstacles) > WALL_STOP
                   for i in range(steps + 1))


def _rect_gap(outline, lo, hi, bottom, top):
    xmin, xmax = min(x for x, _ in outline), max(x for x, _ in outline)
    ymin, ymax = min(y for _, y in outline), max(y for _, y in outline)
    bound = math.hypot(max(lo - xmax, xmin - hi, 0.0), max(bottom - ymax, ymin - top, 0.0))
    if bound > WALL_STOP:
        return bound
    largest = -math.inf
    axes = [(1.0, 0.0), (0.0, 1.0)]
    for (x1, y1), (x2, y2) in zip(outline, outline[1:] + outline[:1]):
        length = math.hypot(x2 - x1, y2 - y1)
        if length:
            axes.append(((y2 - y1) / length, (x1 - x2) / length))
    for nx, ny in axes:
        body = [nx*x + ny*y for x, y in outline]
        rect = [nx*x + ny*y for x in (lo, hi) for y in (bottom, top)]
        largest = max(largest, min(body) - max(rect), min(rect) - max(body))
        if largest > WALL_STOP:
            return largest
    if largest > 0.0:
        corners = [(lo, bottom), (hi, bottom), (hi, top), (lo, top)]
        to_rectangle = min(math.hypot(max(lo - x, x - hi, 0.0), max(bottom - y, y - top, 0.0))
                           for x, y in outline)
        to_body = min(_segment_distance(corner, a, b) for corner in corners
                      for a, b in zip(outline, outline[1:] + outline[:1]))
        return min(to_rectangle, to_body)
    return largest


def _segment_distance(point, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    x, y = point[0] - a[0], point[1] - a[1]
    length_squared = dx * dx + dy * dy
    fraction = max(0.0, min(1.0, (x * dx + y * dy) / length_squared)) if length_squared else 0.0
    return math.hypot(x - dx * fraction, y - dy * fraction)


def stationary_otos_window(poses, brake_since, now, *, max_reported_speed=.04):
    """Confirm rest from recent uncorrected OTOS positions under applied braking."""
    if brake_since is None or not poses or not 0 <= now - poses[-1].t <= .025:
        return False
    newest = poses[-1]
    if not brake_since <= poses[0].t <= newest.t - .120:
        return False
    previous_t = None
    for pose in poses:
        if (pose.otos_status_raw & 0xc2
                or not all(math.isfinite(v) for v in (pose.x, pose.y, pose.h, pose.vx, pose.vy, pose.vh))
                or (previous_t is not None and not 0 < pose.t - previous_t <= .025)
                or math.hypot(pose.x-newest.x, pose.y-newest.y) > .001
                or abs(wrap(math.radians(pose.h-newest.h))) > math.radians(.6)
                or math.hypot(pose.vx, pose.vy) > max_reported_speed or abs(pose.vh) > 12.):
            return False
        previous_t = pose.t
    return True


class ParkingManeuver:
    """Advance on the competition control tick and publish velocity/steering intent."""

    def __init__(self, bay, direction, lane, *, rolling_enabled=True, adaptive_breakaway=False):
        self.bay = bay
        self.direction = direction
        self.lane, self.stage, self.target = bay.targets(direction, lane)
        self.state = "lap_stop"
        self.next_leg = "entry"
        self.motion = None
        self.leg = ""
        self.last_fault = ""
        self.fault_count = 0
        self.rest_since = None
        self.armed_at = 0.0
        self.progress = 0.0
        self.progress_at = 0.0
        self.origin = None
        self.retrace_origin = None
        self.centered_at = None
        self.recheck_at = 0.0
        self.staging_maximum = 0.40 if direction == "CLOCK" and lane >= 0.79 else 0.30
        self.calibrated_staging = direction == "CLOCK"
        self.staging_terminal_distance = 0.06 if self.calibrated_staging else 0.05
        self.rolling_enabled = rolling_enabled and direction == "CLOCK" and lane >= 0.49
        self.rolling_outcome = ""
        self.release_until = None
        self.controller = None
        self.entry_breakaway_trial = direction == "CLOCK" and os.environ.get("CARLTRON_SURVEY_PARKING_BREAKAWAY") == "1"
        self.entry_breakaway_retry = False
        self.adaptive_breakaway = adaptive_breakaway
        self.fast_reverse_entry = adaptive_breakaway
        self.final_stall_retries = 0
        self.duty = None
        self.last_tick = None
        self.lane_realign_attempts = 0
        self.staging_pull_attempts = 0
        self.final_attempt = self.scored_final_attempt = 0
        self.final_misses = []
        self.final_brake_adjustment = 0.0

    def _fault(self, reason):
        if self.last_fault != reason or self.state != "parking_recovery":
            self.fault_count += 1
        self.last_fault = reason
        self.state = "parking_recovery"

    def _start(self, motion, leg, now, obstacles):
        if not self.bay.route_clear(motion, obstacles):
            self._fault(f"{leg}_path_clearance")
            self.recheck_at = now + 0.25
            return self._hold()
        self.motion, self.leg = motion, leg
        self.state = "parking_" + leg
        self.progress = 0.0
        self.armed_at = self.progress_at = now + (0.130 if motion.steer else 0.0)
        self.controller = self._new_controller(leg)
        if leg == "final":
            self.final_attempt += 1
            self.final_turn_sign = math.copysign(1.0, motion.gear * motion.curvature)
        return self._hold(motion.steer)

    def _new_controller(self, leg):
        if leg in ("entry", "lane_realign"):
            controller = ParkingDutyController(0.15, "reverse_entry_turn", adaptive_breakaway=self.adaptive_breakaway,
                                               fast_reverse_entry=leg == "entry" and self.fast_reverse_entry)
            if leg == "entry" and self.entry_breakaway_trial:
                controller.acquisition_ceiling = .26 if self.entry_breakaway_retry else .24
            return controller
        if leg == "final":
            controller = ParkingDutyController(0.15, "parking_turn", adaptive_breakaway=self.adaptive_breakaway)
            if self.final_stall_retries:
                controller.last_output = controller.launch_duty = .16
            return controller
        if leg == "final_retrace" and self.adaptive_breakaway:
            return ParkingDutyController(0.15, "turnaround_forward", adaptive_breakaway=True)
        if leg == "staging":
            ceiling = self.staging_maximum if self.calibrated_staging else None
            return ParkingDutyController(0.12, "reverse_to_staging", staging_ceiling=ceiling)
        if leg in ("lane_adjust", "stage_adjust"):
            return ParkingDutyController(PARKING_TRIM_SPEED_MPS, "straight_alignment", short_trim=True,
                                         adaptive_breakaway=self.adaptive_breakaway,
                                         reverse_stage_trim=self.adaptive_breakaway and leg == "stage_adjust"
                                         and self.motion is not None and self.motion.gear < 0)
        if leg == "stage_pull_forward":
            return ParkingDutyController(0.12, "straight_alignment")
        return None

    def _hold(self, steer=0.0, reason=None):
        return 0.0, steer, reason or self.state

    @property
    def displacement_rest_speed_limit(self):
        # After the entry arc, the reported speed can rebound after the raw
        # position and heading have already settled under the applied brake.
        return .065 if self.fast_reverse_entry and self.leg == "entry" and self.next_leg == "staging" else .04

    def _rest(self, speed, yaw_rate, now, displacement_rest=False):
        if displacement_rest and 0.025 < speed <= self.displacement_rest_speed_limit and abs(yaw_rate) <= 12.0:
            return True
        if speed > 0.025 or abs(yaw_rate) > 12.0:
            self.rest_since = None
            return False
        if self.rest_since is None:
            self.rest_since = now
        return now - self.rest_since >= 0.060

    def _settle_leg(self):
        origin = self.motion.start
        self.motion = None
        self.state = "parking_settling"
        self.rest_since = None
        self.next_leg = {"entry": "staging", "lane_adjust": "entry", "lane_realign": "entry", "staging": "final",
                         "stage_adjust": "final", "stage_pull_forward": "staging", "final": "finish",
                         "entry_retrace": "entry", "final_retrace": "final"}[self.leg]
        if self.leg in ("entry", "final"):
            self.retrace_origin = origin
        if self.leg == "entry":
            self.origin = origin

    def _stage_path(self, p, obstacles):
        try:
            path = StagingPath(p, self.stage, -1)
        except ValueError:
            return None
        return path if self.bay.route_clear(path, obstacles) else None

    def _lane_realign(self, p, now, obstacles):
        if self.lane_realign_attempts >= 2 or math.hypot(p.x-self.lane.x, p.y-self.lane.y) > 0.15:
            return None
        for gear in (1, -1):
            turn = Motion.turn(p, self.lane.yaw, gear)
            if not 0.015 <= turn.distance <= 0.09 or abs(turn.end.y - self.lane.y) >= 0.032:
                continue
            remaining = turn.end.along(self.lane)
            straight = Motion(turn.end, abs(remaining), 1 if remaining > 0 else -1)
            if straight.distance > 0.14:
                continue
            entry = Motion.turn(straight.end, self.stage.yaw, -1)
            if (entry.end.y >= self.stage.y - 0.012 and abs(entry.end.x - self.stage.x) <= 0.028
                    and all(self.bay.route_clear(leg, obstacles) for leg in (turn, straight, entry))):
                self.lane_realign_attempts += 1
                return self._start(turn, "lane_realign", now, obstacles)
        return None

    def _release_to_staging(self, p, signed_speed, now, obstacles):
        speed = -signed_speed
        if speed > 0.24 or signed_speed > 0.03:
            self.rolling_outcome = "release_speed"
        if self.rolling_outcome:
            self.release_until = None
            self._settle_leg()
            return self._hold()
        if now < self.release_until:
            self.duty = -self.controller.last_output
            return -0.15, 0.0, "ok"
        path = self._stage_path(p, obstacles) if abs(wrap(p.yaw - self.stage.yaw)) <= math.radians(12) else None
        self.release_until = None
        if path is None:
            self.rolling_outcome = "staging_connector_unavailable"
            self._settle_leg()
            return self._hold()
        old_effort = self.controller.last_output
        self.origin = self.motion.start
        self.motion, self.leg, self.state = path, "staging", "parking_staging"
        self.progress, self.progress_at = 0.0, now
        self.controller = self._new_controller("staging")
        self.controller.phase = "regulate"
        self.controller.last_output, self.controller.filtered = old_effort, speed
        self.controller.retarget(0.15)
        self.rolling_outcome = "rolling_staging"
        self.duty = -old_effort
        return -0.15, 0.0, "ok"

    def _follow(self, p, signed_speed, yaw_rate, now, dt, obstacles, *, relative_arc=False, pose_age_s=0.):
        motion = self.motion
        if now < self.armed_at:
            return self._hold(motion.steer)
        if self.leg == "final" and self.controller is not None and self.controller.launch_position is None:
            # Recheck after the steering-settle interval. A stationary map
            # correction can change the estimate between admission and launch.
            if not self._at_stage(p):
                self.motion = None
                self.rest_since = None
                self._fault("staging_pose_changed_before_launch")
                return self._hold(reason=self.last_fault)
        speed = max(0.0, signed_speed * motion.gear)
        steer = motion.steer
        if motion.steer:
            angle = wrap(p.yaw - motion.start.yaw)
            progress = angle / (motion.gear * motion.curvature)
            yaw = math.radians(yaw_rate) * math.copysign(1, motion.gear * motion.curvature)
            remaining = motion.distance - progress
            stop_lead = arc_brake_lead(speed, yaw, 1 / abs(motion.curvature), dt)
            if self.leg == "entry" and self.fast_reverse_entry:
                stop_lead = fast_reverse_entry_brake_lead(speed, yaw, 1 / abs(motion.curvature), dt, pose_age_s)
            if self.leg == "final" and self.direction == "COUNTER":
                stop_lead = final_arc_brake_lead(speed, yaw, 1 / abs(motion.curvature), pose_age_s,
                                                 self.final_brake_adjustment)
            if (self.leg == "entry" and not relative_arc and self.rolling_enabled and not self.rolling_outcome
                    and self.controller.phase == "regulate" and 0.09 <= speed <= 0.21 and yaw > 0.5
                    and 0.0 <= remaining * abs(motion.curvature) <= 0.075 * yaw + math.radians(0.5)
                    and abs(p.x - self.stage.x) < 0.035 and p.y - self.stage.y > 0.115):
                release = Motion(p, 0.075 * speed, -1, steer)
                if self.bay.route_clear(release, obstacles) and self._stage_path(release.end, obstacles):
                    self.release_until = now + 0.130
                    self.state = "parking_entry_release"
                    return self._release_to_staging(p, signed_speed, now, obstacles)
        elif isinstance(motion, StagingPath):
            progress, steer = motion.follow(p, self.progress)
            # The pilot brakes against the target's tangent and qualifies an
            # 8 mm radial arrival, even if steering is still correcting.
            remaining = -motion.gear * motion.end.along(p)
            distance = math.hypot(p.x - motion.end.x, p.y - motion.end.y)
            if distance < 0.008:
                self._settle_leg()
                return self._hold(steer)
            stop_lead = staging_stop_lead(speed)
        else:
            progress = motion.gear * motion.start.along(p)
            remaining = motion.distance - progress
            if self.controller and self.controller.reverse_stage_trim:
                stop_lead = reverse_staging_trim_stop_lead(speed)
            else:
                stop_lead = trim_stop_lead(speed) if self.leg in ("lane_adjust", "stage_adjust") else staging_stop_lead(speed)
        if progress > self.progress + 0.002:
            self.progress, self.progress_at = progress, now
        if remaining <= stop_lead:
            self._settle_leg()
            return self._hold(steer)
        # The loaded calibration takes up to about a second to reach its
        # breakaway ceiling. Give it the measured plateau before retrying.
        acquiring = self.controller and self.controller.phase == "acquire"
        progress_window = (2.1 if self.controller.adaptive_breakaway else 1.45) if acquiring else 0.85
        if now - self.progress_at > progress_window:
            self._fault(f"{self.leg}_no_progress")
            self.armed_at = self.progress_at = now + 0.35
            self.rest_since = None
            if self.adaptive_breakaway and self.leg == "final":
                self.retrace_origin = motion.start
                self.motion = None
                self.recheck_at = now + .35
                self.next_leg = "retry_final"
                return self._hold(steer)
            # A partial arc resumes through the established velocity path.
            if motion.steer:
                if (self.entry_breakaway_trial and self.leg == "entry" and not self.entry_breakaway_retry
                        and self.controller is not None and self.controller.phase == "acquire"
                        and self.progress <= .002 and speed <= .012):
                    self.entry_breakaway_retry = True
                    self.controller = self._new_controller(self.leg)
                else:
                    self.controller = None
                self.rolling_outcome = self.rolling_outcome or "stopped_entry"
            return self._hold(steer)
        self.state = "parking_" + self.leg
        target = 0.12
        if motion.steer:
            if self.leg == "entry" and self.fast_reverse_entry:
                target = .15 + .07 * max(0.0, min(1.0, (remaining - .025) / .045))
            else:
                target += 0.03 * max(0.0, min(1.0, (remaining - 0.015) / 0.035))
        elif self.leg in ("lane_adjust", "stage_adjust"):
            target = PARKING_TRIM_SPEED_MPS
            if self.controller and self.controller.reverse_stage_trim:
                target = .12 + .03 * min(1., max(0., remaining) / .025)
        elif self.leg == "staging":
            target = min(self.staging_maximum, staging_speed_cap(remaining, self.staging_terminal_distance,
                         speed, self.calibrated_staging), self.controller.target + 0.85 * dt)
        if self.controller is not None:
            self.controller.retarget(target)
            displacement = (motion.distance - distance if isinstance(motion, StagingPath) else progress)
            self.duty = motion.gear * self.controller.update(speed, dt, max(0.0, displacement))
        return motion.gear * target, steer, "ok"

    def pause(self, now, *, steering_held=False):
        if self.release_until is not None:
            self.rolling_outcome = "interrupted_release"
            self.release_until = None
            self._settle_leg()
        self.rest_since = None
        self.centered_at = None
        self.progress_at = now
        if self.motion is not None and self.motion.steer and not steering_held:
            self.armed_at = now + 0.130

    def tick(self, p, signed_speed, yaw_rate, now, qualified, deadman, obstacles, *, ground_speed=None,
             relative_arc=False, pose_age_s=0., displacement_rest=False):
        dt = 0.02 if self.last_tick is None else max(0.001, min(0.1, now - self.last_tick))
        self.last_tick = now
        self.duty = None
        speed = abs(signed_speed) if ground_speed is None else ground_speed
        if self.state == "parked":
            return self._hold()
        if not qualified or not deadman:
            self.pause(now)
            return self._hold(reason="parking_pose_unqualified" if not qualified else "parking_wait_enable")
        if self.bay.clearance(p, obstacles) <= WALL_STOP:
            self._fault("measured_parking_clearance")
            self.progress_at = now
            return self._hold(reason=self.last_fault)
        if self.motion is not None:
            if self.state == "parking_recovery" and not self._rest(speed, yaw_rate, now):
                self.progress_at = now
                return self._hold(self.motion.steer)
            if self.release_until is not None:
                return self._release_to_staging(p, signed_speed, now, obstacles)
            return self._follow(p, signed_speed, yaw_rate, now, dt, obstacles,
                                relative_arc=relative_arc, pose_age_s=pose_age_s)
        if not self._rest(speed, yaw_rate, now, displacement_rest):
            self.centered_at = None
            return self._hold()
        if now < self.recheck_at:
            return self._hold()
        if self.next_leg == "entry":
            heading_error = abs(wrap(p.yaw - self.lane.yaw))
            along = p.along(self.lane)
            if heading_error <= math.radians(7) and abs(p.y - self.lane.y) < 0.035 and 0.010 < abs(along) <= 0.22:
                return self._start(Motion(p, abs(along), 1 if along > 0 else -1), "lane_adjust", now, obstacles)
            motion = Motion.turn(p, self.stage.yaw, -1)
            if (heading_error <= math.radians(15) and abs(motion.end.x - self.stage.x) <= 0.028
                    and motion.end.y >= self.stage.y - 0.012):
                return self._start(motion, "entry", now, obstacles)
            realign = self._lane_realign(p, now, obstacles)
            if realign is not None:
                return realign
            self._fault("lane_stop_requires_realignment")
        elif self.next_leg == "staging":
            if self._at_stage(p):
                self.next_leg = "final"
            elif abs(wrap(p.yaw - self.stage.yaw)) <= math.radians(12):
                return self._start_staging(p, now, obstacles)
            elif self.origin is not None:
                return self._start(Motion.turn(p, self.origin.yaw, 1), "entry_retrace", now, obstacles)
        elif self.next_leg == "retry_final":
            if self.final_stall_retries >= 2:
                return self._hold(reason="final_arc_retry_limit")
            if self._at_stage(p):
                self.final_stall_retries += 1
                self.next_leg = "final"
                return self._hold()
            retrace = Motion.turn(p, self.retrace_origin.yaw, 1)
            if .01 < retrace.distance < .23 and self.bay.route_clear(retrace, obstacles):
                self.final_stall_retries += 1
                return self._start(retrace, "final_retrace", now, obstacles)
            return self._hold(reason="final_arc_retrace_unqualified")
        elif self.next_leg == "final":
            if not self._at_stage(p):
                return self._start_staging(p, now, obstacles)
            motion = Motion.turn(p, self.target.yaw, -1)
            if abs(p.y - self.stage.y) <= 0.030 and abs(wrap(p.yaw - self.stage.yaw)) <= math.radians(8):
                if min(self.bay.margins(motion.end)) >= 0.002:
                    if self.bay.route_clear(motion, obstacles):
                        return self._start(motion, "final", now, obstacles)
            along = p.along(self.stage)
            if 0.009 < abs(along) <= 0.060 and abs(wrap(p.yaw - self.stage.yaw)) <= math.radians(8):
                return self._start(Motion(p, abs(along), 1 if along > 0 else -1), "stage_adjust", now, obstacles)
            self._fault("final_arc_requires_restaging")
        elif self.next_leg == "finish":
            bay_margin = min(self.bay.margins(p))
            heading_error = wrap(p.yaw - self.target.yaw)
            if bay_margin >= 0.0 and abs(heading_error) <= math.radians(6):
                if self.centered_at is None:
                    self.centered_at = now
                if now - self.centered_at >= 0.130:
                    self.state = "parked"
                return self._hold()
            self.centered_at = None
            if self.direction == "COUNTER" and self.final_attempt > self.scored_final_attempt:
                self.scored_final_attempt = self.final_attempt
                miss = -self.final_turn_sign * heading_error
                if bay_margin >= -.002 and math.radians(6) < abs(miss) <= math.radians(14):
                    self.final_misses = [*self.final_misses[-1:], miss]
                    if len(self.final_misses) == 2 and self.final_misses[0] * miss > 0.0:
                        change = math.copysign(math.radians(2.5), miss)
                        self.final_brake_adjustment = max(-math.radians(4), min(math.radians(4),
                            self.final_brake_adjustment-change))
                else:
                    self.final_misses.clear()
            self._fault("settled_pose_outside_bay")
            if self.retrace_origin is not None:
                reverse = Motion.turn(p, self.retrace_origin.yaw, 1)
                if 0.05 < reverse.distance < 0.23:
                    return self._start(reverse, "final_retrace", now, obstacles)
        return self._hold()

    def _at_stage(self, p):
        return (math.hypot(p.x-self.stage.x, p.y-self.stage.y) <= 0.018
                and abs(p.y-self.stage.y) <= 0.012
                and abs(wrap(p.yaw-self.stage.yaw)) <= math.radians(5))

    def _start_staging(self, p, now, obstacles):
        # A short axial miss can be corrected from rest in either direction.
        # The reverse-only connector otherwise pulls away even when the robot
        # has simply passed the staging target by a few millimetres.
        along = p.along(self.stage)
        lateral = (self.stage.y-p.y)*math.cos(p.yaw) - (self.stage.x-p.x)*math.sin(p.yaw)
        if (0.012 <= abs(along) <= 0.060 and abs(lateral) <= 0.012
                and abs(wrap(p.yaw - self.stage.yaw)) <= math.radians(5)):
            adjustment = Motion(p, abs(along), 1 if along > 0 else -1)
            if self.bay.route_clear(adjustment, obstacles):
                return self._start(adjustment, "stage_adjust", now, obstacles)
        path = self._stage_path(p, obstacles)
        if path is not None:
            return self._start(path, "staging", now, obstacles)
        if -.12 <= along < -.01 and abs(wrap(p.yaw - self.stage.yaw)) <= math.radians(5):
            straight = Motion(p, -along, -1)
            arc = Motion.turn(straight.end, self.target.yaw, -1)
            if (self._at_stage(straight.end) and self.bay.route_clear(straight, obstacles)
                    and self.bay.route_clear(arc, obstacles) and min(self.bay.margins(arc.end)) >= .002):
                return self._start(straight, "stage_adjust", now, obstacles)
        if self.staging_pull_attempts < 2:
            for distance in (0.15, 0.20, 0.25, 0.30, 0.10):
                pull_forward = Motion(p, distance, 1)
                if self.bay.route_clear(pull_forward, obstacles) and self._stage_path(pull_forward.end, obstacles):
                    self.staging_pull_attempts += 1
                    return self._start(pull_forward, "stage_pull_forward", now, obstacles)
        self._fault("staging_connector_unavailable")
        self.recheck_at = now + 0.25
        return self._hold()
