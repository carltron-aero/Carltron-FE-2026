"""Offline registration from geometrically distinct wall segments."""
from dataclasses import dataclass

import numpy as np

from lidar_calibration_models_v3 import corrections
from lidar_otos_causal_core import rotate, wrap
from lidar_wall_consensus import robust_average
from lidar_wall_template import SENSOR_X, WALL_AXIS, WALL_PLANE, geometry


@dataclass(frozen=True)
class Segment:
    wall: int
    axis: int
    values: np.ndarray
    span: float
    scatter: float
    slope: float


def scan_vectors(scan, calibration, motion=None, displacement=None):
    bearing, ranges, _ = scan.T
    dr, da, _, _ = corrections('range-spline-angle', calibration, ranges, bearing)
    beam = bearing + da
    origin = np.broadcast_to([SENSOR_X, 0.], (len(beam), 2))
    if motion is not None:
        origin = rotate(origin, motion[1]) + motion[0]
        beam += motion[1]
    if displacement is not None:
        origin = origin + displacement
    endpoints = origin + (ranges + dr)[:, None] * np.column_stack((np.cos(beam), np.sin(beam)))
    return origin, beam, endpoints


def wall_segments(vectors, pose, *, minimum_cosine=.25, include_inner=False):
    origins, beam, endpoints = vectors
    rotated = rotate(endpoints, pose[2])
    field = rotated + pose[:2]
    expected, cosine, _, along, edge, walls = geometry(beam, pose, origins=rotate(origins, pose[2]) + pose[:2])
    axes = WALL_AXIS[walls]
    residual = field[np.arange(len(walls)), axes] - WALL_PLANE[walls]
    lever = np.where(axes == 0, -rotated[:, 1], rotated[:, 0])
    eligible = (cosine >= minimum_cosine) & (edge > .11)
    if not include_inner:
        eligible &= walls < 4
    eligible &= (expected > .055) & (expected < 4.25) & (abs(residual) < .13)
    sections = np.floor(np.where(eligible, along, 0.) / .09).astype(int)
    result = []
    for wall in np.unique(walls[eligible]):
        mask = eligible & (walls == wall)
        ids = np.flatnonzero(mask)
        data = np.column_stack((lever[ids], residual[ids], cosine[ids]))
        cells = sections[ids]
        values = np.asarray([np.median(data[cells == cell], axis=0) for cell in np.unique(cells)
                             if np.count_nonzero(cells == cell) >= 2])
        if len(values) < 5:
            continue
        x, y, _ = values.T
        span = np.ptp(x)
        distance = x[:, None] - x
        pairs = distance > .24
        slope = np.median((y[:, None] - y)[pairs] / distance[pairs]) if np.any(pairs) else 0.
        noise = y - slope * x
        scatter = 1.4826 * np.median(abs(noise - np.median(noise)))
        result.append(Segment(int(wall), int(WALL_AXIS[wall]), values, float(span), float(scatter), float(slope)))
    return result


def wall_weight(segment):
    return min(1., len(segment.values) / 10) / (1 + (segment.scatter / .016)**2)


def segment_delta(segments, method):
    if method == 'separate':
        heading = [s for s in segments if s.span >= .48 and s.scatter < .028 and abs(s.slope) < .22]
        if not heading:
            return None
        yaw = robust_average([s.slope for s in heading],
                             [wall_weight(s) * s.span**2 for s in heading], .035)
        shifts = []
        for axis in (0, 1):
            group = [s for s in segments if s.axis == axis and s.scatter < .040]
            if not group:
                return None
            offsets = [np.median(s.values[:, 1] - s.values[:, 0] * yaw) for s in group]
            shifts.append(robust_average(offsets, [wall_weight(s) for s in group], .020))
        return -np.r_[shifts, yaw]
    if not segments:
        return None
    design, response, weights = [], [], []
    for s in segments:
        x, residual, incidence = s.values.T
        block = np.zeros((len(x), 3))
        block[:, s.axis] = 1.
        block[:, 2] = x
        design.append(block)
        response.append(residual)
        reliability = np.ones(len(x))
        if method == 'coherent':
            reliability = wall_weight(s) * np.maximum(.15, incidence**2)
        weights.append(np.broadcast_to(reliability, len(x)) / len(x))
    x, y, base = np.vstack(design), np.concatenate(response), np.concatenate(weights)
    weight = base * np.minimum(1., .012 / np.maximum(abs(y), 1e-8))
    info = x.T @ (weight[:, None] * x)
    if np.linalg.eigvalsh(info).min() < .012:
        return None
    return -np.linalg.solve(info, x.T @ (weight * y))


def register_segments(vectors, initial, *, method):
    """Fit visible wall sectors, counting each occupied strip once per wall."""
    pose = np.asarray(initial, dtype=float).copy()
    for _ in range(5):
        segments = wall_segments(vectors, pose)
        delta = segment_delta(segments, method)
        if delta is None:
            return pose, False
        if np.linalg.norm(delta[:2]) < .0005 and abs(delta[2]) < .0005:
            break
        pose += np.clip(delta, [-.04, -.04, -.035], [.04, .04, .035])
        pose[2] = wrap(pose[2])
    support = wall_segments(vectors, pose)
    update = segment_delta(support, method)
    accepted = (update is not None and np.linalg.norm(update[:2]) < .014 and abs(update[2]) < .025
                and np.linalg.norm(pose[:2] - initial[:2]) < .15 and abs(wrap(pose[2] - initial[2])) < .23)
    return pose, bool(accepted)


def consensus_refinement(vectors, pose):
    """Keep a coherent directional update when withheld walls predict it too."""
    segments = wall_segments(vectors, pose)
    if len(segments) < 3:
        return pose
    update = segment_delta(segments, 'coherent')
    if update is None or np.linalg.norm(update[:2]) > .035 or abs(update[2]) > .04:
        return pose
    trials = []
    for withheld in segments:
        keep = [s for s in segments if s is not withheld]
        prediction = segment_delta(keep, 'coherent')
        if prediction is None:
            continue
        x, residual, _ = withheld.values.T
        adjusted = residual + prediction[withheld.axis] + x * prediction[2]
        gain = np.median(abs(residual)) - np.median(abs(adjusted))
        trials.append((prediction, gain))
    if len(trials) < 2:
        return pose
    agreeing = [(delta, gain) for delta, gain in trials
                if np.linalg.norm(delta[:2] - update[:2]) < .012 and abs(delta[2] - update[2]) < .018]
    if len(agreeing) < 2 or np.median([gain for _, gain in agreeing]) < .001:
        return pose
    return pose + update


def directional_measurements(vectors, seed, *, heading_sigma_rad):
    """Provide only measured wall-normal coordinates at the onboard heading."""
    observations = wall_segments(vectors, seed, minimum_cosine=.45)
    result = {}
    for axis in (0, 1):
        group = [s for s in observations if s.axis == axis and s.span >= .35 and s.scatter < .022]
        if not group:
            continue
        values = np.array([np.median(s.values[:, 1]) for s in group])
        if np.ptp(values) > .025 or np.max(abs(values)) > .085:
            continue
        score = [wall_weight(s) for s in group]
        residual = robust_average(values, score, .018)
        lever = float(np.average([np.median(s.values[:, 0]) for s in group], weights=score))
        noise = max(.010, np.max([s.scatter for s in group]))
        sigma = np.hypot(np.hypot(noise, lever * heading_sigma_rad), np.std(values))
        if sigma <= .024:
            result[axis] = (float(seed[axis] - residual), float(sigma))
    return result


def visibility_cost(vectors, pose):
    origins, beam, endpoints = vectors
    expected, cosine, _, _, edge, walls = geometry(beam, pose, origins=rotate(origins, pose[2]) + pose[:2])
    axes = WALL_AXIS[walls]
    field = rotate(endpoints, pose[2]) + pose[:2]
    residual = abs(field[np.arange(len(walls)), axes] - WALL_PLANE[walls])
    valid = (walls < 4) & (cosine > .30) & (edge > .12) & (expected > .055) & (expected < 4.25)
    independent = [np.count_nonzero(valid & (axes == axis) & (residual < .045)) for axis in (0, 1)]
    if min(independent) < 13:
        return np.inf
    # Full visibility includes the outer walls hidden by the nominal island.
    # Count short unexpected hits as lost support, with a bounded penalty.
    penalty = np.full(len(beam), .075**2)
    penalty[valid] = np.minimum(residual[valid], .075)**2
    return float(np.mean(penalty))


def correlative_refinement(vectors, pose):
    """Compare nearby visibility hypotheses, then fit their best local wall strips."""
    winner = pose
    best = visibility_cost(vectors, pose)
    for shift, angle in ((.018, .025), (.007, .009)):
        options = [winner + [dx, dy, dh] for dx in (-shift, 0., shift)
                   for dy in (-shift, 0., shift) for dh in (-angle, 0., angle)
                   if dx or dy or dh]
        for candidate in options:
            loss = visibility_cost(vectors, candidate)
            if loss < best:
                winner, best = candidate, loss
    if np.array_equal(winner, pose):
        return pose
    candidate, accepted = register_segments(vectors, winner, method='equal')
    if accepted and visibility_cost(vectors, candidate) < best:
        return candidate
    return winner


RANGE_EDGES = [.15, .25, .45, .80, 1.35, 2.1, 3.0]
COSINE_EDGES = [.35, .55, .72, .86, .95]
QUALITY_EDGES = [1., 15., 31., 47.]


def return_bins(ranges, incidence, quality):
    return (np.searchsorted(RANGE_EDGES, ranges, side='right'),
            np.searchsorted(COSINE_EDGES, incidence, side='right'),
            np.searchsorted(QUALITY_EDGES, quality, side='right'))


def quality_training_rows(scan, reference, calibration):
    """Remove each wall's offset and linear tilt before learning return weights."""
    origins, beam, points = scan_vectors(scan, calibration)
    expected, cosine, _, along, edge, walls = geometry(beam, reference, origins=rotate(origins, reference[2]) + reference[:2])
    axes = WALL_AXIS[walls]
    rotated = rotate(points, reference[2]) + reference[:2]
    residual = rotated[np.arange(len(walls)), axes] - WALL_PLANE[walls]
    eligible = (walls < 4) & (edge > .12) & (cosine > .25)
    eligible &= (expected > .055) & (expected < 4.25) & (abs(residual) < .105)
    ranges, quality = scan[:, 1], scan[:, 2]
    for wall in np.unique(walls[eligible]):
        ids = np.flatnonzero(eligible & (walls == wall))
        if len(ids) < 18 or np.ptp(along[ids]) < .20:
            continue
        x = np.column_stack((np.ones(len(ids)), along[ids] - np.mean(along[ids])))
        y = residual[ids]
        beta = np.linalg.lstsq(x, y, rcond=None)[0]
        for _ in range(4):
            w = np.sqrt(np.minimum(1., .013 / np.maximum(abs(y - x @ beta), 1e-8)))
            beta = np.linalg.lstsq(x * w[:, None], y * w, rcond=None)[0]
        err = np.clip(abs(y - x @ beta), .004, .065)
        yield (*return_bins(ranges[ids], cosine[ids], quality[ids]), err, np.full(len(ids), 1. / len(ids)))


def learn_return_scale(training_rows):
    """Estimate relative error scales with shrinkage for sparse return bins."""
    shape = (len(RANGE_EDGES) + 1, len(COSINE_EDGES) + 1, len(QUALITY_EDGES) + 1)
    weighted_error = np.zeros(shape)
    count = np.zeros(shape)
    for ranges, incidence, quality, residual, weight in training_rows:
        index = ranges, incidence, quality
        np.add.at(weighted_error, index, weight * residual)
        np.add.at(count, index, weight)
    global_scale = weighted_error.sum() / max(count.sum(), 1e-9)
    range_error = weighted_error.sum(axis=(1, 2))
    range_count = count.sum(axis=(1, 2))
    by_range = (range_error + 3 * global_scale) / (range_count + 3)
    range_incidence = (weighted_error.sum(axis=2) + 3 * by_range[:, None]) / (count.sum(axis=2) + 3)
    detailed = (weighted_error + 2 * range_incidence[:, :, None]) / (count + 2)
    return range_incidence, detailed, count


def return_weights(scan, vectors, pose, scale):
    origins, beam, _ = vectors
    _, cosine, _, _, _, _ = geometry(beam, pose, origins=rotate(origins, pose[2]) + pose[:2])
    distance, incidence, quality = return_bins(scan[:, 1], cosine, scan[:, 2])
    predicted = scale[distance, incidence, quality] if scale.ndim == 3 else scale[distance, incidence]
    # Cap the ratio and normalize inside each map wall in the solver.
    return np.clip((.014 / np.maximum(predicted, .003))**2, .25, 4.)
