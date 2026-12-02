"""Report compact LiDAR returns in robot coordinates during a localization gap."""

from collections import deque
from bisect import bisect_right

import numpy as np

from survey_floor_contrast import floor_contrast


def compact_clusters(scan):
    """Find compact surfaces separated from adjacent LiDAR beams."""
    ranges = np.asarray(scan["ranges"], dtype=float)
    angles = scan["angle_min"]+np.arange(len(ranges))*scan["angle_increment"]
    valid = np.isfinite(ranges) & (ranges >= scan["range_min"]) & (ranges <= scan["range_max"])
    delta = np.subtract(ranges, np.roll(ranges, 1), where=valid & np.roll(valid, 1),
                        out=np.zeros_like(ranges))
    breaks = np.flatnonzero(~valid | ~np.roll(valid, 1) | (abs(delta) >= .10))
    if not len(breaks):
        return []
    clusters = []
    for start, end in zip(breaks, np.r_[breaks[1:], breaks[0]+len(ranges)]):
        if not 4 <= end-start <= 35:
            continue
        indices = np.arange(start, end) % len(ranges)
        first, last = indices[0], indices[-1]
        before, after = (first-1) % len(ranges), (last+1) % len(ranges)
        if not valid[indices].all():
            continue
        values = ranges[indices]
        if not .45 <= np.median(values) <= 2.15 or np.ptp(values) > .08:
            continue
        if ranges[before]-values[0] < .10 or ranges[after]-values[-1] < .10:
            continue
        points = values[:, None]*np.column_stack((np.cos(angles[indices]), np.sin(angles[indices])))
        width = np.linalg.norm(points[-1]-points[0])
        if not .018 <= width <= .092:
            continue
        surface = np.median(points, axis=0)
        centre = surface+.025*surface/np.linalg.norm(surface)+[.0975, 0.]
        clusters.append((centre, bool(valid[before] and valid[after])))
    return clusters


class RelativePresence:
    def __init__(self):
        self.recent = deque(maxlen=5)

    def update(self, now, scan, colour_witness):
        current = [(point, measured, None if measured else colour_witness(point))
                   for point, measured in compact_clusters(scan)]
        self.recent.append((now, current))
        result = []
        for point, measured, frame in current:
            if not measured and frame is None:
                continue
            votes = []
            for stamp, cluster in self.recent:
                if now-stamp > .36:
                    continue
                close = [(np.linalg.norm(point-old), planes, rgb) for old, planes, rgb in cluster
                         if planes or rgb is not None]
                best = min(close, default=None, key=lambda row: row[0])
                if best and best[0] <= .14:
                    votes.append(best)
            measured_votes = sum(planes for _, planes, _ in votes)
            distinct_rgb = {rgb for _, _, rgb in votes if rgb is not None}
            if len(votes) >= 3 and (measured_votes >= 3 or len(distinct_rgb) >= 2):
                result.append(point)
        return result


def unregistered_presence(run):
    """Retain body-relative presence only while a field pose is unavailable."""
    tracker = RelativePresence()
    rgb_times, rgb_indices = run.available["rgb"]
    published = []
    for now, index in zip(*run.available["lidar"]):
        capture, _, scan, _ = run.sweeps[index]
        pose, _ = run.pose(capture, now)
        if pose is not None:
            tracker.recent.clear()
            continue
        rgb_position = bisect_right(rgb_times, now)-1
        rgb = rgb_indices[rgb_position] if rgb_position >= 0 else None

        def colour_witness(point):
            if rgb is None or abs(run.camera[rgb].stamp-capture) > .085:
                return None
            image, _ = run.image(rgb)
            # floor_contrast uses a finite workspace for ray clipping. Use
            # a local frame large enough that no modelled wall clips a ray.
            origin = np.array([4., 4.])
            fit = floor_contrast(image, run.lens, (origin, 0.), origin+point, 8., (9., 9., 10., 10.),
                                 maximum_range_m=2.15)
            return rgb if fit.get("colour") and abs(fit["offset_mm"]) <= 35 else None

        for point in tracker.update(now, scan, colour_witness):
            published.append(dict(t=now-run.start, capture_s=capture, xy_robot_m=point.tolist()))
    return published
