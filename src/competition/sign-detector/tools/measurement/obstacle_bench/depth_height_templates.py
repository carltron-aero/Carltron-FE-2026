"""Offline silhouette comparison for the three legal sign heights."""

import math

import numpy as np

from analyze_obstacle_height import FX, FY
from survey_perception_models import LENS_HEIGHT, U, V, rotation


LEVELS = np.array([.050, .100, .150])
LABELS = ("short", "standard", "tall")
PIXEL_OFFSETS = np.array([-3, -2, -1, 0, 1, 2, 3])


def rectangle_entries(origin, rays, lower, upper):
    parallel = abs(rays) < 1e-10
    with np.errstate(divide="ignore", invalid="ignore"):
        bounds = (np.array((lower, upper))[:, None, :]-origin)/rays
    near = np.where(parallel, -np.inf, np.min(bounds, axis=0)).max(axis=1)
    far = np.where(parallel, np.inf, np.max(bounds, axis=0)).min(axis=1)
    outside = (parallel & ((origin < lower) | (origin > upper))).any(axis=1)
    return np.where((far > np.maximum(near, 0.)) & ~outside, near, np.inf)


def nominal_depth_height_guides(origin, heading, goal, floor):
    """Project the floor and nominal heights at the expected sign footprint."""
    u = U[0]
    rays = np.column_stack((np.ones_like(u), u))@rotation(heading)
    axial = rectangle_entries(origin, rays, goal-.025, goal+.025)
    columns = np.flatnonzero(np.isfinite(axial) & (axial >= .04))
    if not columns.size:
        return []
    pitch, roll = floor[:2]
    guides = []
    for height in (0., *LEVELS):
        # Canvas coordinates put each native pixel centre at index + 0.5.
        rows = 50.-FY*(pitch+roll*u[columns]+(height-LENS_HEIGHT)/axial[columns])
        if rows.max() >= 0 and rows.min() <= 100:
            points = np.column_stack((columns+.5, rows)).round(2).tolist()
            guides.append(dict(height_mm=round(1000*height), points=points))
    return guides


def depth_height_templates(codes, axial, area, pose, origin, camera_yaw, goal, island, *, trace=None):
    """Compare rendered square faces against raw returns and explicit clearing rays."""
    forward, lateral = area["target_forward_m"], area["target_lateral_m"]
    if forward < .13 or forward > 2.1 or abs(lateral) > .70*forward+.08:
        return dict(reason="Slot outside depth projection")
    pitch, roll = area["floor_coefficients"]
    heading = pose[1]+camera_yaw
    camera_axes = rotation(heading)
    rays = np.column_stack((np.ones(100), U[0]))@camera_axes
    island = np.asarray(island)
    wall = rectangle_entries(origin, rays, island[:2], island[2:])
    valid = (codes > 0) & (codes < 255)
    # Search a few bearing pixels for alignment. Let the depth convention
    # move measured range along those rays without translating the field slot.
    tolerance = .020+.036*forward
    shifts = (-.055*forward, -.015*forward, .025*forward)
    options = []
    for shift in PIXEL_OFFSETS:
        centre = goal + np.array([0., shift*forward/FX])@camera_axes
        surface = rectangle_entries(origin, rays, centre-.025, centre+.025)
        cols = np.flatnonzero(np.isfinite(surface) & (surface > 0) & (wall > surface+.020))
        if cols.size < 2:
            continue
        z = axial[:, cols]
        observable = valid[:, cols]
        surface = surface[cols]
        for axial_shift in shifts:
            measured_face = surface+axial_shift
            expected_height = LENS_HEIGHT+(V[:, cols]-pitch-roll*U[:, cols])*measured_face
            residual = z-measured_face
            hit = observable & (abs(residual) <= tolerance)
            backdrop = z[observable & (expected_height >= .176) & (expected_height <= .225)]
            backdrop_gap = float(np.median(backdrop)-np.median(measured_face)) if backdrop.size >= 4 else 0.
            edge_limit = max(tolerance, min(.185*forward, .30*backdrop_gap))
            mixed = observable & (residual > tolerance) & (residual <= edge_limit)
            far = observable & (residual > max(tolerance+.065, .16*forward, edge_limit))
            near = observable & (residual < -tolerance-.030)
            core = (expected_height >= .010) & (expected_height <= .046)
            base = (hit & core).sum()
            enough = base >= max(3, math.ceil(.18*core.sum()))
            if not enough or (near & core).sum() > base:
                continue
            support = (expected_height >= .012) & (expected_height <= .175)
            n = support.sum()
            if not n:
                continue
            for height_index, h in enumerate(LEVELS):
                # One row at the rim can combine the sign and backdrop. Give
                # it less weight than the interior of the face or clear space.
                rim = np.clip(abs(expected_height-h)*FY/measured_face, .25, 1.)
                within = support & (expected_height <= h)
                upper = support & ~within
                observed_inside = (hit & within).sum()
                if observed_inside < 6 or np.count_nonzero((hit & within).any(axis=0)) < 2:
                    continue
                inside_support = (rim*(hit & within)).sum()+.50*(rim*(mixed & within)).sum()
                above_support = (rim*(far & upper)).sum()
                failures = (rim*((far & within) | (hit & upper))).sum()+.55*(rim*(mixed & upper)).sum()
                score = (inside_support+.6*above_support-1.5*failures-.65*(near & within).sum())/n
                score -= .009*abs(shift)+.012*abs(axial_shift)/tolerance
                options.append((float(score), height_index, len(cols), observed_inside, cols, hit | mixed, far,
                                expected_height, round(float(axial_shift)*1000), int(shift)))
    if not options:
        return dict(reason="No range-supported sign footprint")
    ranked = sorted(options, reverse=True, key=lambda row: row[0])
    # The lower stub can score well after a poor bearing/range fit. Reject a
    # level if another plausible projection exposes solid returns well above it.
    contradictions = set()
    for score, label, _, points, _, hit, _, expected, _, _ in ranked:
        if score < .12 or points < 8:
            continue
        for index, level in enumerate(LEVELS[:-1]):
            upper = hit & (expected >= level+.026) & (expected <= .176)
            if (upper.sum() >= 4 and np.count_nonzero(upper.any(axis=0)) >= 2
                    and np.count_nonzero(upper.any(axis=1)) >= 2):
                contradictions.add(index)
    compatible = [row for row in ranked if row[1] not in contradictions]
    if compatible:
        ranked = compatible
    best, label, columns, points, cols, hit, far, z, shift_mm, pixels = ranked[0]
    second = next((row[0] for row in ranked if row[1] != label), None)
    if second is None and len(contradictions) == len(LEVELS)-1:
        second = max((row[0]-.075 for row in options if row[1] != label), default=best)
    margin = best-second if second is not None else 0.
    h = LEVELS[label]
    around = (z > h) & (z <= h+.045)
    clearing = int((far & around).sum())
    far_cols = int(np.count_nonzero((far & around).any(axis=0)))
    # Without a clearing ray, two of the legal heights can present the
    # same measured prefix. Preserve the hypothesis and leave the class open.
    vote = LABELS[label] if best >= .15 and margin >= .040 and far_cols >= 2 else None
    diagnostic = dict(candidate_mm=round(h*1000), candidate_score=round(best, 3), margin=round(margin, 3),
                      height_class=vote, points=int(points), columns=columns, clearing=clearing,
                      clearing_columns=far_cols, shift_mm=shift_mm, shift_px=pixels,
                      scores={LABELS[index]: round(next((row[0] for row in ranked if row[1] == index), -1.), 3)
                              for index in range(len(LEVELS))})
    if trace is not None:
        for name, mask in (("template_body", hit & (z >= .010) & (z <= h)),
                           ("template_clear", far & around), ("template_conflict", hit & around)):
            trace[name] = np.zeros_like(codes, dtype=bool)
            trace[name][:, cols] = mask
    return diagnostic
