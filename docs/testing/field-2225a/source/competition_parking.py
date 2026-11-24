"""The obstacle-race parking maneuver, in the competition field frame."""

from bisect import bisect_left
from dataclasses import dataclass
import json
import math
from pathlib import Path

if __package__:
    from .parking_control import ParkingDutyController, arc_brake_lead, final_arc_brake_lead, staging_speed_cap, staging_stop_lead, trim_stop_lead
else:
    from parking_control import ParkingDutyController, arc_brake_lead, final_arc_brake_lead, staging_speed_cap, staging_stop_lead, trim_stop_lead

FIELD_HALF = 1.5
BAY_DEPTH = 0.200
BODY_LENGTH = 0.2303
DEFAULT_GAP = 0.345
WALL_STOP = 0.015
MIN_ENTRY_LANE = 0.40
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

    @property
    def curvature(self):
        return -math.copysign(1.0 / RADII[1 if self.steer > 0.0 else -1], self.steer) if self.steer else 0.0

    def at(self, distance):
        travel = distance * self.gear
        p = self.start
        k = self.curvature
        if not k:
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
    """Run the checked departure with heading gates at both arc ends."""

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
        self.straight_start = straight.start
        self.merge_start = merge.start
        # At the 0.16 m/s departure speed, the measured steering onset delay
        # carries the rear axle another 16–19 mm toward the lane.
        early = min(.016, .5 * straight.distance)
        early_merge = Motion.turn(straight.at(straight.distance - early), 0.0, 1)
        early_tail = Motion(early_merge.end, tail.distance, 1)
        self.merge_lead = early if all(bay.route_clear(leg, obstacles) for leg in (early_merge, early_tail)) else 0.0
        self.phase = "pullout"
        self.progress = 0
        self.bay = bay
        self.obstacles = obstacles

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
        if (self.phase == "align" and pose.x >= self.goal.x - 0.012 and abs(pose.y - self.goal.y) < 0.030
                and abs(wrap(pose.yaw)) < math.radians(10)):
            return None
        if self.progress >= len(self.points) - 2:
            raise ValueError("Bay exit lane alignment did not qualify")

        if self.phase == "pullout":
            lead = math.radians(min(10.0, max(2.0, .085*max(0.0, yaw_rate_dps))))
            if wrap(math.pi/2 - pose.yaw) > lead:
                return -0.80
            self.phase = "straight"
        if self.phase == "straight":
            heading_error = wrap(math.pi/2 - pose.yaw)
            if pose.y < self.merge_start.y - self.merge_lead or abs(heading_error) > math.radians(12):
                if pose.y > self.merge_start.y + .032:
                    raise ValueError("Bay exit merge heading did not qualify")
                return self._straight_steering(heading_error, pose.x - self.straight_start.x)
            self.phase = "merge"
        if self.phase == "merge":
            lead = math.radians(min(10.0, max(2.0, .085*max(0.0, -yaw_rate_dps))))
            if wrap(pose.yaw) > lead:
                return 0.80
            self.phase = "align"
        return self._straight_steering(wrap(-pose.yaw), self.goal.y - pose.y)

    @staticmethod
    def _straight_steering(heading_error, lateral_error):
        curvature = 7.0 * heading_error + 35.0 * lateral_error
        sign = -1 if curvature >= 0 else 1
        return sign * min(0.30, 0.80 * math.atan(0.104 * abs(curvature)) / math.atan(0.104 / RADII[sign]))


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
        left, right = self.center - self.gap / 2, self.center + self.gap / 2
        wall_top = self.depth - FIELD_HALF
        bay = min(_rect_gap(outline, lo, hi, -FIELD_HALF, wall_top)
                  for lo, hi in ((left - 0.020, left), (right, right + 0.020)))
        obstacle = min((_rect_gap(outline, x - radius, x + radius, y - radius, y + radius)
                        for x, y, radius in obstacles), default=math.inf)
        return min(outer, inner, bay, obstacle)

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


def stationary_otos_window(poses, brake_since, now):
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
                or math.hypot(pose.vx, pose.vy) > .04 or abs(pose.vh) > 12.):
            return False
        previous_t = pose.t
    return True


class ParkingManeuver:
    """Advance on the competition control tick and publish velocity/steering intent."""

    def __init__(self, bay, direction, lane, *, rolling_enabled=True):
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
            return ParkingDutyController(0.15, "reverse_entry_turn")
        if leg == "final":
            return ParkingDutyController(0.15, "parking_turn")
        if leg == "staging":
            ceiling = self.staging_maximum if self.calibrated_staging else None
            return ParkingDutyController(0.12, "reverse_to_staging", staging_ceiling=ceiling)
        if leg in ("lane_adjust", "stage_adjust"):
            return ParkingDutyController(0.10, "straight_alignment", short_trim=True)
        if leg == "stage_pull_forward":
            return ParkingDutyController(0.12, "straight_alignment")
        return None

    def _hold(self, steer=0.0, reason=None):
        return 0.0, steer, reason or self.state

    def _rest(self, speed, yaw_rate, now, displacement_rest=False):
        if displacement_rest and 0.025 < speed <= 0.04 and abs(yaw_rate) <= 12.0:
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
            stop_lead = trim_stop_lead(speed) if self.leg in ("lane_adjust", "stage_adjust") else staging_stop_lead(speed)
        if progress > self.progress + 0.002:
            self.progress, self.progress_at = progress, now
        if remaining <= stop_lead:
            self._settle_leg()
            return self._hold(steer)
        # The loaded calibration takes up to about a second to reach its
        # breakaway ceiling. Give it the measured plateau before retrying.
        progress_window = 1.45 if self.controller and self.controller.phase == "acquire" else 0.85
        if now - self.progress_at > progress_window:
            self._fault(f"{self.leg}_no_progress")
            self.armed_at = self.progress_at = now + 0.35
            self.rest_since = None
            # A partial arc resumes through the established velocity path.
            if motion.steer:
                self.controller = None
                self.rolling_outcome = self.rolling_outcome or "stopped_entry"
            return self._hold(steer)
        self.state = "parking_" + self.leg
        target = 0.12
        if motion.steer:
            target += 0.03 * max(0.0, min(1.0, (remaining - 0.015) / 0.035))
        elif self.leg in ("lane_adjust", "stage_adjust"):
            target = 0.10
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
        if self.staging_pull_attempts < 2:
            for distance in (0.15, 0.20, 0.25, 0.30, 0.10):
                pull_forward = Motion(p, distance, 1)
                if self.bay.route_clear(pull_forward, obstacles) and self._stage_path(pull_forward.end, obstacles):
                    self.staging_pull_attempts += 1
                    return self._start(pull_forward, "stage_pull_forward", now, obstacles)
        self._fault("staging_connector_unavailable")
        self.recheck_at = now + 0.25
        return self._hold()
