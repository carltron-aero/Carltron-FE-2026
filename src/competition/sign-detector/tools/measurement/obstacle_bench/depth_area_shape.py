"""Fit a floor-registered sign silhouette from nearby depth returns."""

import math

import numpy as np

from analyze_obstacle_height import FX, FY
from depth_height_templates import LABELS, LEVELS, rectangle_entries
from survey_perception_models import LENS_HEIGHT, U, V, rotation


GRID_M = .0125
HALF_SIGN_M = .025
HEIGHT_SUPPORT = (.010, .190)


def footprint_seeds(points, origin, goal):
    """Generate square centres from returns on the two camera-facing sides."""
    inward = np.sign(goal-origin)*HALF_SIGN_M
    side_shifts = np.array([(inward[0], step) for step in (-HALF_SIGN_M, 0, HALF_SIGN_M)]
                         + [(step, inward[1]) for step in (-HALF_SIGN_M, 0, HALF_SIGN_M)])
    offsets = points[:, None]+side_shifts-goal
    cells, counts = np.unique(np.rint(offsets.reshape(-1, 2)/GRID_M), axis=0, return_counts=True)
    offsets = cells*GRID_M
    order = np.argsort(-(counts/(1+4*np.linalg.norm(offsets, axis=1))), kind="stable")
    return offsets[order[:32]]


def depth_area_shape(codes, axial, above, area, origin, heading, goal, island, *,
                     slots=None, lateral_constraint=None, assume_missing_clears=False, trace=None, frame=None):
    """Place the footprint using the area returns before comparing all heights."""
    pitch, roll = area["floor_coefficients"][:2]
    if frame is None:
        vertical = V-pitch-roll*U
        measured_height = LENS_HEIGHT+axial*vertical
        valid = (codes > 0) & (codes < 255)
        floor = valid & (abs(measured_height) <= .009) & (V < pitch+roll*U)
    else:
        vertical, measured_height, valid, floor = frame.vertical, frame.height, frame.valid, frame.floor
    observed = above & (measured_height >= HEIGHT_SUPPORT[0]) & (measured_height <= .25)
    base = observed & (measured_height <= .050)
    if base.sum() < 6 or np.count_nonzero(base.any(axis=0)) < 2:
        return dict(reason="Too few nearby lower-face returns")

    if frame is None:
        camera_axes = rotation(heading)
        rays = np.column_stack((np.ones(100), U[0]))@camera_axes
        bounds = np.asarray(island)
        wall = rectangle_entries(origin, rays, bounds[:2], bounds[2:])
    else:
        rays, wall = frame.rays, frame.wall
    base_points = origin+axial[base, None]*rays[np.nonzero(base)[1]]
    placements = []
    for offset in footprint_seeds(base_points, origin, goal):
        displacement = float(np.linalg.norm(offset))
        if displacement > .18:
            continue
        if lateral_constraint is not None:
            across, measured_offset, tolerance = lateral_constraint
            if abs(offset@across-measured_offset) > tolerance:
                continue
        centre = goal+offset
        face = rectangle_entries(origin, rays, centre-HALF_SIGN_M, centre+HALF_SIGN_M)
        columns = np.flatnonzero(np.isfinite(face) & (face >= .06) & (wall > face+.016))
        if columns.size < 2:
            continue
        z = face[columns]
        prediction = LENS_HEIGHT+vertical[:, columns]*z
        delta = axial[:, columns]-z
        tolerance = .017+.028*z
        lower = (prediction >= .012) & (prediction <= .050)
        base_hit = lower & base[:, columns] & (abs(delta) <= tolerance)
        if base_hit.sum() < 5 or np.count_nonzero(base_hit.any(axis=0)) < 2:
            continue

        # Above the floor the area bounds positive sign evidence. Within and
        # below the projected base, use agreement with the full-frame floor.
        local_columns = slice(max(0, columns[0]-2), min(100, columns[-1]+3))
        typical_face = float(np.median(z))
        floor_window = (LENS_HEIGHT+vertical[:, local_columns]*typical_face >= -.056) & (
            LENS_HEIGHT+vertical[:, local_columns]*typical_face <= -.006)
        floor_support = floor[:, local_columns] & floor_window
        floor_cols = int(np.count_nonzero(floor_support.any(axis=0)))
        support = (prediction >= .010) & (prediction <= HEIGHT_SUPPORT[1])
        solid = observed[:, columns] & (abs(delta) <= tolerance)
        # Credit the projected width, including measured side returns. A
        # single bright strip should not win over the body of the sign.
        face_columns = np.count_nonzero((solid & support).sum(axis=0) >= 2)
        density = base_hit.sum()/max(1, lower.sum())
        score = (.62*density + .23*face_columns/len(columns)
                 + .12*min(1., floor_cols/len(columns)) - .62*displacement)
        clipped = columns[0] == 0 or columns[-1] == 99
        placements.append((float(score), columns, z, prediction, solid, delta, tolerance, local_columns,
                           floor_support, floor_cols, offset, clipped))

    if not placements:
        return dict(reason="No supported 50 mm footprint in the area")
    score, columns, z, predicted, solid, delta, tolerance, local_cols, floor_support, floor_cols, offset, clipped = max(
        placements, key=lambda row: row[0])
    support = (predicted >= HEIGHT_SUPPORT[0]) & (predicted <= HEIGHT_SUPPORT[1])
    # Farther pixels above the sign can witness the backdrop outside the area.
    # Use its actual range to avoid reading blended edge pixels as clear.
    background_band = valid[:, columns] & (predicted >= .195) & (predicted <= .25) & (delta >= .10)
    background_range_gap = delta[background_band]
    clear_gap = max(.090, .36*float(np.median(background_range_gap))) if background_range_gap.size >= 4 else .095+.11*z
    measured_far = valid[:, columns] & (delta >= clear_gap)
    far = measured_far | ~valid[:, columns] if assume_missing_clears else measured_far
    mixed = observed[:, columns] & (delta > tolerance) & (delta < clear_gap)
    foreground = valid[:, columns] & (delta < -tolerance-.035)
    votes = []
    for h in LEVELS:
        inside = support & (predicted <= h)
        above_top = support & ~inside
        rim = np.clip(abs(predicted-h)*FY/z, .35, 1.)
        rewards = (rim*(solid & inside)).sum()+.40*(rim*(mixed & inside)).sum()+.45*(rim*(far & above_top)).sum()
        conflicts = (rim*((far & inside) | (solid & above_top))).sum()+.70*(rim*(mixed & above_top)).sum()
        votes.append(float((rewards-1.50*conflicts-.75*(foreground & inside).sum())/max(1, support.sum())))
    best = int(np.argmax(votes))
    margin = votes[best]-sorted(votes)[-2]
    h = LEVELS[best]
    within = support & (predicted <= h)
    above_top = (predicted > h) & (predicted <= h+.045)
    clears = far & above_top
    unknown = ~valid[:, columns] & above_top
    # A measured lower bound can rule out both shorter signs even when the
    # upper edge has no usable range behind it. Require solid interior rows.
    tall_body = solid & (predicted >= .128) & (predicted <= .164)
    tall_rows = np.flatnonzero(tall_body.sum(axis=1) >= 2)
    upper_conflict = (solid | mixed) & (predicted > h+.012) & (predicted <= HEIGHT_SUPPORT[1])
    face = solid & within
    clear_cols = int(np.count_nonzero(clears.any(axis=0)))
    span = h*FY/float(np.median(z))
    grown_above = np.count_nonzero(upper_conflict.any(axis=0)) >= 2 and upper_conflict.sum() >= 3
    slot_margin = None
    if slots is not None:
        other_slots = slots[np.linalg.norm(slots-goal, axis=1) > .001]
        if other_slots.size:
            distance_to_other = float(np.linalg.norm(other_slots-(goal+offset), axis=1).min())
            slot_margin = distance_to_other-float(np.linalg.norm(offset))
    ambiguous_slot = slot_margin is not None and slot_margin < HALF_SIGN_M
    passed = (score >= .38 and votes[best] >= .14 and margin >= .065 and face.sum() >= 9 and span >= 3.
              and clear_cols >= 2 and floor_cols >= 2 and not clipped and not grown_above and not ambiguous_slot)
    if trace is not None:
        for key, mask in (("area_shape_body", face), ("area_shape_edge", mixed & within),
                          ("area_shape_clear", clears), ("area_shape_conflict", upper_conflict)):
            trace[key] = np.zeros_like(valid)
            trace[key][:, columns] = mask
        trace["area_shape_floor"] = np.zeros_like(valid)
        trace["area_shape_floor"][:, local_cols] = floor_support
    tall_lower_bound = (score >= .44 and floor_cols >= 2 and not ambiguous_slot
                        and tall_body.sum() >= 4 and bool(np.any(np.diff(tall_rows) == 1)))
    if frame is not None and trace is None:
        return dict(height_class=LABELS[best] if passed else None, margin=round(margin, 3),
                    placement_score=round(score, 3), points=int(face.sum()), columns=int(len(columns)),
                    clearing_columns=clear_cols, floor_columns=floor_cols, upper_conflict=int(upper_conflict.sum()),
                    tall_lower_bound=bool(tall_lower_bound), ambiguous_slot=ambiguous_slot,
                    offset_mm=np.round(offset*1000).astype(int).tolist())
    guides = []
    for height in (0., *LEVELS):
        y = 50.-FY*(pitch+roll*U[0, columns]+(height-LENS_HEIGHT)/z)
        guides.append(dict(height_mm=round(1000*height), points=np.column_stack((columns+.5, y)).round(2).tolist()))
    return dict(candidate_mm=round(1000*h), height_class=LABELS[best] if passed else None,
                score=round(votes[best], 3), margin=round(margin, 3), placement_score=round(score, 3),
                points=int(face.sum()), columns=int(len(columns)), clearing_columns=clear_cols, floor_columns=floor_cols,
                upper_conflict=int(upper_conflict.sum()), unknown_above=int(unknown.sum()),
                zero_above=int(((codes[:, columns] == 0) & unknown).sum()),
                saturated_above=int(((codes[:, columns] == 255) & unknown).sum()),
                measured_above=int((~unknown & above_top).sum()), far_above=int((measured_far & above_top).sum()),
                tall_lower_bound=bool(tall_lower_bound),
                expected_column=round(49.5-FX*area["target_lateral_m"]/
                    max(area["target_forward_m"], .01), 1), fitted_column=float(np.median(columns)),
                ambiguous_slot=ambiguous_slot, slot_margin_mm=round(slot_margin*1000) if slot_margin is not None else None,
                offset_mm=np.round(offset*1000).astype(int).tolist(), scores=dict(zip(LABELS, (round(v, 3) for v in votes))),
                guides=guides)
