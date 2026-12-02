"""Compare the first LiDAR hit under both Open Challenge corridor geometries."""

import numpy as np

from . import open_layout as layout


NOMINAL = (.60, 1.00)
MIN_SECTOR_RETURNS = 20
MIN_SUPPORT_BINS = 4
MIN_SUPPORT_SPREAD_M = .12
MIN_SUPPORT_RATIO = 3
FULL_GEOMETRY = 'full first-hit geometry'
TIGHT_GEOMETRY = 'tight first-hit geometry'
NOMINAL_GEOMETRY = 'nominal first-hit geometry'
GEOMETRY_PROFILES = {
    FULL_GEOMETRY: (.10, .025, .045, False),
    TIGHT_GEOMETRY: (.025, .010, .025, False),
    NOMINAL_GEOMETRY: (0., 0., 0., True),
}
NARROW_LAYOUTS = tuple(np.flatnonzero(layout.LAYOUTS[:, side] == NOMINAL[0]) for side in range(4))
WIDE_LAYOUTS = tuple(np.flatnonzero(layout.LAYOUTS[:, side] == NOMINAL[1]) for side in range(4))


def island_bounds(gaps):
    return gaps[..., [1, 0]], 3.-gaps[..., [3, 2]]


def first_hit(origins, rays, outer, gaps, inset=0.):
    low, high = island_bounds(gaps)
    inner, incidence = layout.first_island_hit(origins[None], rays[None],
                                              low[:, None]+inset, high[:, None]-inset)
    return np.minimum(inner, outer), inner < outer, incidence


def observed_bounds(history, faces, tolerance, measured_pad):
    low = np.full(4, NOMINAL[0]-tolerance)
    high = np.full(4, NOMINAL[1]+tolerance)
    for side in np.flatnonzero(np.isfinite(faces)):
        low[side] = min(history[side])-measured_pad
        high[side] = max(history[side])+measured_pad
    return low, high


def evidence_vote(counts, bins, total, *, minimum_support=8, minimum_sector=MIN_SECTOR_RETURNS,
                  minimum_fraction=.25):
    winner = 0 if counts[0] >= counts[1] else 1
    if (total >= minimum_sector and bins[winner] and counts[winner] >= minimum_support
            and counts[winner] >= MIN_SUPPORT_RATIO*counts[1-winner] and counts[winner] >= minimum_fraction*total):
        return 1 if winner == 0 else -1
    return 0


def support_distribution(mask, rays, points):
    """Report the occupied two-degree bins and Cartesian span of the selected echoes."""
    if not np.any(mask):
        return 0, 0.
    angles = np.degrees(np.arctan2(rays[mask, 1], rays[mask, 0]))
    bins = np.unique(np.floor((angles+180.)/2.).astype(int))
    return len(bins), float(np.ptp(points[mask], axis=0).max())


def compare_walls(origins, rays, ranges, face_bounds, *, profile=FULL_GEOMETRY, diagnostics=None,
                  minimum_support=8, minimum_sector=MIN_SECTOR_RETURNS):
    """Count distinct finite echoes that agree with one complete world model."""
    votes = np.zeros(4, dtype=np.int8)
    if not len(ranges):
        if diagnostics is not None:
            empty = np.empty(0, dtype=int)
            zero = np.zeros(2, dtype=int)
            diagnostics.extend([(0, 0, 0, 0, empty, empty, empty, empty, empty, zero, zero, zero)]*4)
        return votes
    outer, outer_incidence = layout.outer_hit(origins, rays)
    points = origins + rays*ranges[:, None]
    tolerance, pose_margin, measured_pad, exact = GEOMETRY_PROFILES[profile]
    low, high = observed_bounds(face_bounds.history, face_bounds.bounds, tolerance, measured_pad)
    # Each pair differs by the full 400 mm at the target wall. Measured
    # neighboring faces replace nominal guesses on both sides of a pair.
    nominal = np.broadcast_to(layout.LAYOUTS, (4, *layout.LAYOUTS.shape)).copy()
    for side in range(4):
        for neighbor in range(4):
            if neighbor != side and np.isfinite(face_bounds.bounds[neighbor]):
                nominal[side, :, neighbor] = (low[neighbor]+high[neighbor])*.5
    shapes, inverse = np.unique(nominal.reshape(-1, 4), axis=0, return_inverse=True)
    hit, inside, incidence = first_hit(origins, rays, outer, shapes)
    normal = np.where(inside, incidence, outer_incidence)
    error = np.abs(ranges-hit)*normal
    # The rest of the scan selects the neighboring-wall explanation. The
    # vote itself only uses bearings where the target wall moves the first hit.
    # Score the unique rectangles before expanding the small index table.
    # Observed neighbors make many of the 64 hypotheses identical.
    fits = ((normal >= .30) & (error <= .055)).sum(axis=-1)[inverse].reshape(4, 16)
    shape_ids = inverse.reshape(4, 16)
    beam_slack = .055 + .014*ranges
    for side, (narrow_ids, wide_ids) in enumerate(zip(NARROW_LAYOUTS, WIDE_LAYOUTS, strict=True)):
        pair_fit = np.maximum(fits[side, narrow_ids], fits[side, wide_ids])
        pair = np.argmax(pair_fit)
        selected = shape_ids[side, [narrow_ids[pair], wide_ids[pair]]]
        n, w = hit[selected]

        if exact:
            first = last = np.stack((n, w))
        else:
            # The nearest and farthest possible first hits bound every rectangle
            # in the envelope, including both possibilities for an unseen neighbor.
            near = np.repeat(low[None], 2, axis=0)
            far = np.repeat(high[None], 2, axis=0)
            near[:, side] = np.array(NOMINAL)-tolerance
            far[:, side] = np.array(NOMINAL)+tolerance
            if np.isfinite(face_bounds.bounds[side]):
                cls = int(face_bounds.bounds[side] >= .80)
                near[cls, side] = low[side]
                far[cls, side] = high[side]
            first, _, _ = first_hit(origins, rays, outer, near, -pose_margin)
            last, _, _ = first_hit(origins, rays, outer, far, pose_margin)
        relative = (w-n >= .14) | (first[1]-last[0] >= .14)
        distinct = relative & (np.max(normal[selected], axis=0) >= .30)
        agrees = (ranges >= first-beam_slack) & (ranges <= last+beam_slack)
        narrow = distinct & agrees[0] & (ranges < first[1]-beam_slack)
        wide = distinct & agrees[1] & (ranges > last[0]+beam_slack)
        counts = np.array([np.count_nonzero(narrow), np.count_nonzero(wide)])
        if diagnostics is None:
            bins = [layout.coherent(mask, rays, points, min_bins=MIN_SUPPORT_BINS, spread=MIN_SUPPORT_SPREAD_M)
                    for mask in (narrow, wide)]
        else:
            angular_bins, spans = zip(*(support_distribution(mask, rays, points) for mask in (narrow, wide)))
            bins = [count if count >= MIN_SUPPORT_BINS and span >= MIN_SUPPORT_SPREAD_M else 0
                    for count, span in zip(angular_bins, spans, strict=True)]
        total = np.count_nonzero(distinct)
        votes[side] = evidence_vote(counts, bins, total, minimum_support=minimum_support, minimum_sector=minimum_sector)
        if diagnostics is not None:
            sector = np.flatnonzero(distinct)
            # Positions are predicted range in centimeters along the same
            # recorded ray. The viewer can draw either hypothetical endpoint.
            diagnostics.append((
                int(votes[side]), *map(int, counts), int(total),
                np.flatnonzero(narrow), np.flatnonzero(wide), sector,
                np.rint(n[sector]*100).astype(int), np.rint(w[sector]*100).astype(int),
                np.asarray(bins, dtype=int),
                np.asarray(angular_bins, dtype=int), np.asarray(spans)*1000,
            ))
    return votes
