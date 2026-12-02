"""Read the Open direction encoded by the car's position along its start box."""

import math

import numpy as np


START_SWEEPS = 10
_MIN_VOTES = 7
_PLANE_BIN_M = .012
_PLANE_TOLERANCE_M = .024
_START_EDGE_ALLOWANCE_M = .025
_END_SPAN_TOLERANCE_M = .075
_END_WINDOWS = {'direct': (0., 7., 0., 12.), 'focused': (1., 11., 7., 17.),
                'wide': (4., 36., 0., 40.)}


def _wrapped(angle):
    return (angle + 180.) % 360. - 180.


def chord_angle(scans, *, separation=6):
    chords = np.concatenate([scan[separation:]-scan[:-separation] for scan in scans])
    length = np.linalg.norm(chords, axis=1)
    chords = chords[(length >= .012) & (length <= .22)]
    return _axis_from_chords(chords)


def _axis_from_chords(chords):
    if len(chords) < 12:
        return None
    angles = (-np.degrees(np.arctan2(chords[:, 1], chords[:, 0])) + 45.) % 90. - 45.
    counts, edges = np.histogram(angles, bins=90, range=(-45, 45))
    center = edges[int(np.argmax(counts))]+.5
    near = angles[np.abs(angles-center) < 2.]
    return float(np.median(near))


def _end_axis(scans, bearings):
    axes = []
    for angle in (0., 180.):
        pieces = []
        for points, bearing in zip(scans[:4], bearings[:4]):
            keep = (np.abs(_wrapped(bearing-angle)) <= 17.) & (np.linalg.norm(points, axis=1) >= .68)
            chord = points[5:]-points[:-5]
            dx, dy = np.abs(chord.T)
            pieces.append(chord[keep[5:] & keep[:-5] & (dy >= .026) & (dx <= .4*dy) & (dy <= .17)])
        axes.append(_axis_from_chords(np.concatenate(pieces)))
    front, rear = axes
    return None if front is None or rear is None or abs(front-rear) > 3. else (front+rear)/2.


def _repeated_planes(samples):
    distances = np.concatenate([distance for distance, _ in samples])
    bins = np.rint(distances/_PLANE_BIN_M).astype(int)
    if not len(bins):
        return []
    counts = np.bincount(bins)
    planes = []
    for idx in np.argsort(-counts, kind="stable")[:24]:
        if counts[idx] == 0:
            break
        center = idx*_PLANE_BIN_M
        if any(abs(center-distance) < .052 for distance, _ in planes):
            continue
        support = []
        for distance, angle_bin in samples:
            hit = np.abs(distance-center) <= _PLANE_TOLERANCE_M
            if len(np.unique(angle_bin[hit])) >= 3:
                support.append(distance[hit])
        if len(support) >= _MIN_VOTES:
            planes.append((float(np.median(np.concatenate(support))), len(support)))
        if len(planes) == 6:
            break
    return planes


def _probe_end_planes(projected, angles, profile):
    front, rear = [], []
    front_min, front_max, rear_min, rear_max = _END_WINDOWS[profile]
    for x, angle in zip(projected, angles):
        degree = np.rint(angle).astype(int)
        usable = (np.abs(x) >= .68) & (np.abs(x) <= 2.4)
        front_error = np.abs(angle)
        rear_error = 180.-front_error
        forward = usable & (front_min <= front_error) & (front_error <= front_max)
        backward = usable & (rear_min <= rear_error) & (rear_error <= rear_max)
        front.append((x[forward], degree[forward]))
        rear.append((-x[backward], degree[backward]))
    return _repeated_planes(front), _repeated_planes(rear)


def _narrow_side_pair(scans, bearings, axis):
    theta = math.radians(axis)
    left, right = [], []
    for scan, bearing in zip(scans, bearings):
        y = scan[:, 0]*math.sin(theta)+scan[:, 1]*math.cos(theta)
        angle = _wrapped(bearing+axis)
        degree = np.rint(angle).astype(int)
        valid = (.06 <= np.abs(y)) & (np.abs(y) <= 1.05)
        l = valid & (np.abs(angle-90.) <= 9.)
        r = valid & (np.abs(angle+90.) <= 9.)
        left.append((y[l], degree[l]))
        right.append((-y[r], degree[r]))
    pairs = [(l, r) for l, _ in _repeated_planes(left) for r, _ in _repeated_planes(right)]
    if any(.86 <= l+r <= 1.15 for l, r in pairs):
        return None
    narrow = [(l, r) for l, r in pairs if abs(l+r-.60) <= .075]
    return min(narrow, key=lambda pair: abs(sum(pair)-.60), default=None)


def encoded_open_direction(scans, args, diagnostics=None):
    """Require a repeated opposing outer-wall pair and a unique left-edge band."""
    if len(scans) < START_SWEEPS:
        return None
    scans = [scan[np.isfinite(scan).all(axis=1)] for scan in scans[-START_SWEEPS:]]
    bearings = [np.degrees(np.arctan2(scan[:, 1], scan[:, 0])) for scan in scans]
    keep = [180.-np.abs(bearing) > 6. for bearing in bearings]
    scans = [scan[mask] for scan, mask in zip(scans, keep)]
    bearings = [bearing[mask] for bearing, mask in zip(bearings, keep)]

    measured_axis = _end_axis(scans, bearings)
    aligned_axis = chord_angle(scans[:4])
    axes = list(dict.fromkeys(axis for axis in (measured_axis, aligned_axis, 0.) if axis is not None))
    front_to_lidar = args.robot_length_m-args.robot_rear_overhang_m-args.lidar_offset_x
    rear_to_lidar = args.robot_rear_overhang_m+args.lidar_offset_x
    bands = [(f"{direction}:{column+1}", direction, low, high)
             for column in range(2)
             for direction, low, high in (
                 ("CLOCK", 1.+.5*column+front_to_lidar, 1.1+.5*column+front_to_lidar),
                 ("COUNTER", 1.9-.5*column-rear_to_lidar, 2.-.5*column-rear_to_lidar))]
    results = []
    witnesses = []
    for axis in axes:
        theta = math.radians(axis)
        projected = [scan[:, 0]*math.cos(theta)-scan[:, 1]*math.sin(theta) for scan in scans]
        angles = [_wrapped(bearing+axis) for bearing in bearings]
        witnesses.append((axis, projected, angles))
    paired = False
    # Use the tight profiles first. Widen only if none returned a full field span.
    for profiles in (('direct', 'focused'), ('wide',)):
        if paired:
            break
        for axis, projected, angles in witnesses:
            for profile in profiles:
                fronts, rears = _probe_end_planes(projected, angles, profile)
                pairs = [(abs(front+rear-3.), front, rear, fv, rv)
                         for front, fv in fronts for rear, rv in rears if abs(front+rear-3.) <= _END_SPAN_TOLERANCE_M]
                for gap_error, front, rear, fv, rv in pairs:
                    for band, direction, low, high in bands:
                        if low-_START_EDGE_ALLOWANCE_M <= front <= high+_START_EDGE_ALLOWANCE_M:
                            results.append((gap_error, dict(direction=direction, band=band, front_m=front, rear_m=rear,
                                                            front_votes=fv, rear_votes=rv, axis_deg=axis, profile=profile)))
                if pairs:
                    paired = True
                    break
    qualifying_bands = {item['band'] for _, item in results}
    if len(qualifying_bands) != 1:
        if diagnostics is not None:
            diagnostics['reason'] = ('open_direction_bands_disagree' if qualifying_bands else
                                     'open_distance_outside_start_bands' if paired else 'open_end_wall_pair_missing')
        return None
    # Axes are tried in priority order. Compare span agreement within each fit.
    first_axis = results[0][1]["axis_deg"]
    proof = min((row for row in results if row[1]["axis_deg"] == first_axis), key=lambda row: row[0])[1]
    sides = _narrow_side_pair(scans, bearings, first_axis)
    if sides is not None:
        proof["narrow_sides_m"] = sides
    return proof
