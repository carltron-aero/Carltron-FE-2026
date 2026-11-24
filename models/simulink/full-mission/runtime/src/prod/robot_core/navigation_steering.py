"""Pure Pursuit on a path accepted by the navigation planner."""

from bisect import bisect_left
from dataclasses import dataclass
import math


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


@dataclass(frozen=True, slots=True)
class SteeringReference:
    path: 'SteeringPath'
    previous_deg: float
    filter_duration_s: float
    allow_relative_pose: bool = True


@dataclass(frozen=True, slots=True)
class SteeringPath:
    points: tuple
    distances: tuple
    segments: tuple
    lookahead_m: float
    speed_schedule: tuple | None

    @classmethod
    def from_navigation(cls, navigation):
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
        return cls(points, distances, tuple(segments), navigation["lookahead_distance_m"], speed_schedule)

    def curvature(self, pose, projection_limit, projection_window):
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
        if best_sq > projection_limit**2:
            return None
        lookahead = self.lookahead_m
        if self.speed_schedule is not None:
            lookahead, _, _ = speed_lookahead(pose, *self.speed_schedule)
        index = min(len(self.points)-1, bisect_left(self.distances, progress+lookahead))
        x, y = self.points[index]
        dx, dy = x-pose.x, y-pose.y
        norm_sq = dx*dx+dy*dy
        if norm_sq <= 1e-6:
            return 0.0
        heading = math.radians(pose.h)
        return 2.0*(-math.sin(heading)*dx+math.cos(heading)*dy)/norm_sq
