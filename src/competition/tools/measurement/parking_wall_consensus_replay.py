"""Offline wall-normal corrections driven by numeric LiDAR and local OTOS motion."""
from collections import Counter, deque

import numpy as np

from curve_wall_aware_shadow import absolute_midpoint_inputs
from lidar_otos_causal_core import rotate, wrap
from lidar_sector_registration import scan_vectors, wall_segments
from lidar_wall_template import SENSOR_X, WALL_AXIS, WALL_PLANE


POLICIES = ('quality', 'agreement', 'quality-agreement', 'inner-agreement', 'inner-preferred', 'anchor',
            'carried-outer', 'carried-inner', 'carried-verified')


def close_axis(pose):
    sensor = pose[:2] + rotate([SENSOR_X, 0.], pose[2])
    distances = abs(sensor[WALL_AXIS[:4]] - WALL_PLANE[:4])
    wall = int(np.argmin(distances))
    return wall, int(WALL_AXIS[wall]), float(distances[wall])


def wall_quality(packet, result, pose, wall, axis, *, include_inner=True):
    return sweep_wall_quality(packet, result, pose, ((wall, axis),), include_inner=include_inner)[wall]


def sweep_wall_quality(packet, result, pose, faces, *, include_inner=True):
    scan, _, dt, _, motion, _ = absolute_midpoint_inputs(packet)
    velocity = result['quality'].get('sweep_velocity_delta_mps', (0., 0.))
    displacement = dt[:, None] * rotate(velocity, -pose[2])
    vectors = scan_vectors(scan, packet['calibration']['parameters'], motion, displacement)
    segments = wall_segments(vectors, pose, minimum_cosine=.48, include_inner=include_inner)
    return {wall: wall_reports(vectors, pose, wall, axis, include_inner=include_inner, segments=segments)
            for wall, axis in faces}


def wall_reports(vectors, pose, wall, axis, *, include_inner, segments=None):
    reports = []
    sensor = pose[:2] + rotate([SENSOR_X, 0.], pose[2])
    if segments is None:
        segments = wall_segments(vectors, pose, minimum_cosine=.48, include_inner=include_inner)
    for segment in segments:
        if segment.axis != axis:
            continue
        lever, residual, incidence = segment.values.T
        bias = float(np.median(residual))
        # The range floor and heading term keep dense correlated returns from
        # making a short or one-sided segment look arbitrarily precise.
        sigma = np.hypot(.007 + segment.scatter, .013 * abs(np.median(lever)))
        if segment.span < .28 or abs(segment.slope) > .085 or segment.scatter > .019:
            continue
        if np.percentile(abs(residual - bias), 80) > .024 or abs(bias) > .055:
            continue
        reports.append(dict(wall=segment.wall, near=segment.wall == wall,
                            position=float(pose[axis] - bias), sigma=float(sigma),
                            distance=float(abs(sensor[axis] - WALL_PLANE[segment.wall])),
                            span=segment.span, sectors=len(lever), incidence=float(np.median(incidence))))
    return reports


def weighted_normal(pose, quality, wall, axis, reports, *, prefer_inner=False):
    coordinate = float(pose[axis])
    candidates = [r for r in reports if not r['near']]
    close_fit = quality.get('normal', {}).get(wall)
    if not candidates:
        return coordinate, .023 if close_fit is None else .015, None
    far = min(candidates, key=lambda r: r['sigma'])
    gap = abs(far['position'] - coordinate)
    if far['wall'] >= 4 and gap > (.045 if prefer_inner else .027):
        return coordinate, .015, None
    near_sigma = .023 if close_fit is None else .010 + close_fit['scatter_m']
    weight = near_sigma**2 / (near_sigma**2 + far['sigma']**2)
    if prefer_inner and far['wall'] >= 4:
        weight = max(.80, weight)
    return coordinate + weight * (far['position'] - coordinate), float(
        np.clip(np.hypot(far['sigma'], .35 * gap), .009, .028)), far['wall']


def local_otos_at(history, stamp):
    """Interpolate only between samples that had arrived by the update."""
    if len(history) < 2:
        return None
    for right, left in zip(reversed(history), reversed(list(history)[:-1])):
        if left.t <= stamp <= right.t and 0 < right.t - left.t <= .05:
            weight = (stamp - left.t) / (right.t - left.t)
            left_yaw = np.radians(left.h)
            heading = left_yaw + weight * wrap(np.radians(right.h) - left_yaw)
            return np.array([left.x + weight * (right.x - left.x),
                             left.y + weight * (right.y - left.y), heading])
        if stamp > right.t:
            return None
    return None


class WallPolicy:
    def __init__(self, mode):
        if mode not in POLICIES:
            raise ValueError(mode)
        self.mode = mode
        self.history = deque(maxlen=5)
        self.approach = deque(maxlen=10)
        self.wall = None
        self.stats = Counter()
        self.details = []
        self.last_local = None

    def update(self, packet, result, state, history):
        pose = np.array(result['pose'])
        wall, axis, distance = close_axis(state.x)
        stamp = result['measurement_t']
        speed = np.linalg.norm(state.x[3:5])
        sample = local_otos_at(history, stamp)
        carried = self.mode.startswith('carried')
        if sample is not None and carried:
            if self.last_local is not None:
                previous_t, previous = self.last_local
                elapsed = stamp - previous_t
                travel = np.linalg.norm(sample[:2] - previous[:2])
                if elapsed <= 0 or elapsed > .22 or travel > .022 + 1.5 * elapsed:
                    self.history.clear()
                    self.approach.clear()
                    self.stats['otos_history_reset'] += 1
            self.last_local = (stamp, sample)
        verified = self.mode == 'carried-verified'
        if carried and sample is not None and .27 <= distance <= .43 and speed < .40:
            self.approach.append((stamp, wall, pose[axis], sample.copy(), state.x[2]))
        # Apply the experiment anywhere the scanner is in the close regime.
        # The parked pose and the intended path are never inputs.
        blend = float(np.clip((.32 - distance) / .10, 0., 1.) *
                      np.clip((.55 - speed) / .18, 0., 1.))
        if blend == 0:
            self.history.clear()
            return result
        if wall != self.wall:
            self.history.clear()
            self.wall = wall
        self.stats['close_scans'] += 1
        coordinate = float(pose[axis])
        sigma = .015
        reports = []
        if self.mode in ('quality', 'quality-agreement', 'inner-agreement', 'inner-preferred', 'carried-inner',
                         'carried-verified'):
            if 'wall_reports' in result:
                reports = result['wall_reports'].get(wall, [])
            else:
                reports = wall_quality(packet, result, pose, wall, axis, include_inner='inner' in self.mode or verified)
            self.stats['distant_outer_visible'] += any(r['wall'] < 4 and not r['near'] for r in reports)
            self.stats['inner_visible'] += any(r['wall'] >= 4 for r in reports)
            if not verified:
                coordinate, sigma, used = weighted_normal(pose, result['quality'], wall, axis, reports,
                                                           prefer_inner=self.mode == 'inner-preferred')
                if used is not None:
                    self.stats['inner_used' if used >= 4 else 'distant_outer_used'] += 1
        predicted = float(state.x[axis])
        if self.mode != 'quality' and sample is not None:
            heading = state.x[2] - sample[2]
            transported = [old_value + rotate(sample[:2] - old_local, heading)[axis]
                           for t, old_local, old_value in self.history if 0 < stamp - t <= .25]
            self.history.append((stamp, sample[:2], coordinate))
            if len(transported) >= 2:
                agreed = float(np.median(transported + [coordinate]))
                if abs(agreed - coordinate) > .010:
                    self.stats['temporal_disagreement'] += 1
                coordinate = agreed
            if self.mode == 'anchor':
                # Large changes in map-vs-odometry offset enter at a bounded
                # rate. Propagate motion with OTOS before computing the bound.
                coordinate = predicted + float(np.clip(coordinate - predicted, -.012, .012))
            if carried:
                projected = [normal + rotate(sample[:2] - local[:2], heading - local[2])[axis]
                             for t, face, normal, local, heading in self.approach
                             if face == wall and 0 <= stamp - t <= 3.5
                             and np.linalg.norm(sample[:2] - local[:2]) <= .42]
                if len(projected) >= 4 and np.ptp(projected) <= .026:
                    agreement = float(np.median(projected))
                    residual = coordinate - agreement
                    coordinate = agreement + .30 * float(np.clip(residual, -.025, .025))
                    if verified:
                        inner = [r for r in reports if r['wall'] >= 4 and r['distance'] > .45]
                        if inner:
                            best = min(inner, key=lambda r: r['sigma'])
                            gap = best['position'] - agreement
                            authority = float(np.clip((.025 - abs(gap)) / .012, 0., 1.))
                            coordinate += .40 * authority * (best['position'] - coordinate)
                            self.stats['verified_inner_used' if authority else 'inner_disagreement'] += 1
                    self.stats['carried_approach'] += 1
        self.details.append([stamp, wall, distance, float(pose[axis]), float(coordinate), reports])
        value = float(pose[axis] + blend * (coordinate - pose[axis]))
        normal = dict(position_m=value, spread_m=max(0., .015 + blend * (sigma - .015) - .006))
        return dict(result, normal_observations={axis: normal})
