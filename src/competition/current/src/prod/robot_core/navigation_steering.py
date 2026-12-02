"""Pure Pursuit on a path accepted by the navigation planner."""

from bisect import bisect_left
from dataclasses import dataclass
import math
from types import SimpleNamespace


def steering_from_curvature(curvature, wheelbase, limit, sign):
    angle = sign * math.degrees(math.atan(curvature * max(wheelbase, 1e-6)))
    return max(-limit, min(limit, angle))


def filter_steering(raw, previous, duration, rate, alpha, limit):
    step = max(0.0, rate) * duration
    limited = previous + max(-step, min(step, raw - previous))
    alpha = max(0.0, min(1.0, alpha))
    return max(-limit, min(limit, (1.0 - alpha) * limited + alpha * raw))


def speed_lookahead(pose, minimum, maximum, max_speed):
    heading = math.radians(float(getattr(pose, "h", 0.0) or 0.0))
    vx = float(getattr(pose, "vx", 0.0) or 0.0)
    vy = float(getattr(pose, "vy", 0.0) or 0.0)
    forward_speed = vx * math.cos(heading) + vy * math.sin(heading)
    scale = min(1.0, abs(forward_speed) / max_speed)
    return minimum + (maximum - minimum) * scale, forward_speed, scale


def offset_course_corner_speed_cap(pose):
    # Begin on the incoming top straight and release on the west straight.
    entry = max(0., min(1., (.50 - pose.x) / .30))
    exit = max(0., min(1., (pose.y - .40) / .27))
    weight = entry**2 * (3. - 2.*entry) * exit**2 * (3. - 2.*exit)
    return 1.35 - .10 * weight


@dataclass(frozen=True, slots=True)
class SteeringReference:
    path: 'SteeringPath'
    previous_deg: float
    filter_duration_s: float
    allow_relative_pose: bool = True
    parking_stop: tuple[float, float, float] | None = None


@dataclass(frozen=True, slots=True)
class SteeringPath:
    points: tuple
    distances: tuple
    segments: tuple
    lookahead_m: float
    speed_schedule: tuple | None
    pose_lead_s: float = 0.0
    corner_study: str = "stock"
    exit_lead_s: float = 0.0

    @classmethod
    def from_navigation(cls, navigation, *, corner_study="stock", lookahead_scale=1.0):
        path = navigation["path"]
        points = tuple((p["x"], p["y"]) for p in path)
        distances = tuple(p["distance_m"] for p in path)
        segments = []
        for i, (ax, ay) in enumerate(points[:-1]):
            bx, by = points[i+1]
            dx, dy = bx-ax, by-ay
            length_sq = dx*dx+dy*dy
            if length_sq > 1e-12:
                segments.append((i, ax, ay, dx, dy, 1.0/length_sq))
        schedule = navigation["straightness_metrics"]
        speed_schedule = None
        if schedule.get("mode") == "obstacle_speed":
            speed_schedule = tuple(schedule[key] for key in ("obstacle_speed_lookahead_min_m",
                "obstacle_speed_lookahead_max_m", "obstacle_speed_lookahead_max_speed_mps"))
            minimum, maximum, top_speed = speed_schedule
            speed_schedule = minimum*lookahead_scale, maximum*lookahead_scale, top_speed
        pose_lead = float(navigation.get("steering_pose_lead_s", 0.0))
        exit_lead = float(navigation.get("steering_exit_lead_s", 0.0))
        return cls(points, distances, tuple(segments), navigation["lookahead_distance_m"]*lookahead_scale, speed_schedule,
                   max(0.0, min(0.05, pose_lead)) if math.isfinite(pose_lead) else 0.0, corner_study,
                   max(0.0, min(0.030, exit_lead)) if math.isfinite(exit_lead) else 0.0)

    def curvature(self, pose, projection_limit, projection_window):
        progress = self._project(pose, projection_limit, projection_window)
        if progress is None:
            return None
        baseline = self._pursuit_at(pose, progress)
        if not (self.pose_lead_s or self.exit_lead_s) or getattr(pose, "otos_travel_mode", ""):
            return baseline
        yaw_rate = getattr(pose, "vh", None)
        _, speed, _ = speed_lookahead(pose, 0.0, 0.0, 1.0)
        if yaw_rate is None or not math.isfinite(yaw_rate) or not math.isfinite(speed) or speed < 0.65:
            return baseline
        lead = self.pose_lead_s or self.exit_lead_s * self._exit_weight(progress)
        if not lead:
            return baseline
        travel = min(0.075, speed * lead)
        yaw_deg = max(-8.0, min(8.0, yaw_rate * lead))
        midpoint = math.radians(pose.h + yaw_deg / 2.0)
        ahead = SimpleNamespace(x=pose.x + travel * math.cos(midpoint),
                                y=pose.y + travel * math.sin(midpoint),
                                h=pose.h + yaw_deg, vx=pose.vx, vy=pose.vy)
        ahead_progress = self._project(ahead, projection_limit, projection_window)
        advanced = None if ahead_progress is None else self._pursuit_at(ahead, ahead_progress)
        return baseline if advanced is None else advanced

    def _pursuit(self, pose, projection_limit, projection_window):
        progress = self._project(pose, projection_limit, projection_window)
        return None if progress is None else self._pursuit_at(pose, progress)

    def _project(self, pose, projection_limit, projection_window):
        best_sq = math.inf
        progress = 0.0
        for i, ax, ay, dx, dy, inverse in self.segments:
            if self.distances[i] > projection_window:
                break
            px, py = pose.x-ax, pose.y-ay
            u = max(0.0, min(1.0, (px*dx+py*dy)*inverse))
            error = (px-u*dx)**2+(py-u*dy)**2
            if error < best_sq:
                best_sq = error
                progress = self.distances[i]+u*(self.distances[i+1]-self.distances[i])
        return None if best_sq > projection_limit**2 else progress

    def _pursuit_at(self, pose, progress):
        lookahead = self.lookahead_m
        speed = 0.0
        if self.speed_schedule is not None:
            lookahead, speed, _ = speed_lookahead(pose, *self.speed_schedule)
        weight = self.corner_study_weight(pose, speed)
        if weight and self.corner_study == "short":
            lookahead -= weight * min(.06, max(0., lookahead-.32))
        index = min(len(self.points)-1, bisect_left(self.distances, progress+lookahead))
        x, y = self.points[index]
        dx, dy = x-pose.x, y-pose.y
        norm_sq = dx*dx+dy*dy
        if norm_sq <= 1e-6:
            return 0.0
        heading = math.radians(pose.h)
        pursuit = 2.0*(-math.sin(heading)*dx+math.cos(heading)*dy)/norm_sq
        if weight and self.corner_study == "feedforward":
            # Keep the pursuit error correction and replace part of the turn
            # it would request even from the nominal spline position.
            before = self._point(progress-.02)
            rx, ry = self._point(progress)
            after = self._point(progress+.02)
            nominal_heading = math.atan2(after[1]-before[1], after[0]-before[0])
            ndx, ndy = x-rx, y-ry
            nominal = 2.*(-math.sin(nominal_heading)*ndx+math.cos(nominal_heading)*ndy)/max(ndx*ndx+ndy*ndy, 1e-6)
            preview = progress + .09*speed
            a, b, c = (self._point(preview+offset) for offset in (-.06, 0., .06))
            ux, uy = b[0]-a[0], b[1]-a[1]
            vx, vy = c[0]-b[0], c[1]-b[1]
            denom = math.hypot(ux, uy) * math.hypot(vx, vy) * math.hypot(ux+vx, uy+vy)
            if denom > 1e-7:
                desired = 2.*(ux*vy-uy*vx)/denom
                pursuit += weight * .65 * max(-2., min(2., desired-nominal))
        return pursuit

    def _exit_weight(self, progress):
        def curvature(s):
            (ax, ay), (bx, by), (cx, cy) = (self._point(s+offset) for offset in (-.065, 0., .065))
            u, v, x, y = bx-ax, by-ay, cx-bx, cy-by
            length = math.hypot(u,v)*math.hypot(x,y)*math.hypot(u+x,v+y)
            return abs(2*(u*y-v*x)/length) if length > 1e-8 else 0.

        falling = curvature(progress)-curvature(progress+.14)
        return min(1., max(0., (falling-.30)/.65))

    def corner_study_weight(self, pose, speed):
        if self.corner_study == "stock" or getattr(pose, "otos_travel_mode", "") or not speed >= .65:
            return 0.0
        # Blend in before this arc and blend out as it joins the west straight.
        entry = max(0., min(1., (.15-pose.x)/.28))
        exit = max(0., min(1., (pose.y-.40)/.27))
        return entry**2 * (3.-2.*entry) * exit**2 * (3.-2.*exit)

    def _point(self, distance):
        at = max(0., min(self.distances[-1], distance))
        j = min(len(self.points)-1, max(1, bisect_left(self.distances, at)))
        start, end = self.distances[j-1:j+1]
        u = (at-start)/(end-start) if end > start else 0.
        (x, y), (xx, yy) = self.points[j-1:j+1]
        return x + u*(xx-x), y + u*(yy-y)
