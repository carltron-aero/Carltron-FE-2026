"""Open corridor evidence in the zero-to-three metre competition frame."""

from collections import deque
from itertools import product
import math

import numpy as np


SECTIONS = ("bottom", "left", "top", "right")
AXIS = (1, 0, 1, 0)
SIGN = (1, 1, -1, -1)
LAYOUTS = np.array(list(product((.6, 1.), repeat=4)))
LIMITS = np.column_stack((LAYOUTS[:, 1], LAYOUTS[:, 0], 3-LAYOUTS[:, 3], 3-LAYOUTS[:, 2]))
INSIDE_CLEARANCE_GAP_M = .83
INSIDE_LANE_M = .58
CORNER_RADIUS_M = .33
APPROACH_SPEED_MPS = 1.05
REACTION_S = .15
POSITION_RESERVE_M = .045


def first_island_hit(origins, ray, low, high):
    """First intersection and normal-component magnitude for finite rays."""
    low, high = np.asarray(low), np.asarray(high)
    # Use separate slabs. Reducing a broadcast (rectangle, ray, axis)
    # array and gathering the winning normal costs more than the two
    # elementwise comparisons, particularly at native beam counts.
    x_enter, x_exit = _slab(origins[..., 0], ray[..., 0], low[..., 0], high[..., 0])
    y_enter, y_exit = _slab(origins[..., 1], ray[..., 1], low[..., 1], high[..., 1])
    start = np.maximum(x_enter, y_enter)
    hit = (start > 0) & (np.minimum(x_exit, y_exit) >= start)
    incidence = np.where(x_enter >= y_enter, abs(ray[..., 0]), abs(ray[..., 1]))
    return np.where(hit, start, np.inf), incidence


def _slab(origin, direction, lo, hi):
    parallel = abs(direction) < 1e-9
    safe = np.where(parallel, 1., direction)
    a, b = (lo-origin)/safe, (hi-origin)/safe
    # Preserve the parallel slab's entry value for the normal selection.
    # An empty slab excludes rays running parallel outside its bounds.
    parallel_exit = np.where((origin < lo) | (origin > hi), -np.inf, np.inf)
    return (np.where(parallel, -np.inf, np.minimum(a, b)),
            np.where(parallel, parallel_exit, np.maximum(a, b)))


def outer_hit(origins, ray):
    bound = np.where(ray >= 0, 3., 0.)
    t = np.divide(bound-origins, ray, out=np.full_like(ray, np.inf), where=abs(ray)>1e-9)
    axis = t.argmin(axis=1)
    i = np.arange(len(ray))
    return t[i, axis], abs(ray[i, axis])


def coherent(mask, rays, points, *, min_bins=3, spread=.075):
    row = points[mask]
    if len(row) < min_bins or np.ptp(row, axis=0).max() < spread:
        return 0
    angles = np.degrees(np.arctan2(rays[mask, 1], rays[mask, 0]))
    bins = len(np.unique(np.floor((angles+180.)/2.).astype(int)))
    return bins if bins >= min_bins else 0


def signed_vote(close, wide):
    return 1 if close and not wide else -1 if wide and not close else 0


def observe(origins, rays, ranges, *, require_clearance=False, diagnostics=None):
    """Compare face returns, cutoff rays and rectangular wall hypotheses."""
    points = origins + rays*ranges[:, None]
    outer, outer_incidence = outer_hit(origins, rays)
    # Missing echoes never enter the input. For every beam compare both side
    # classes across all hypotheses for the as-yet unknown adjacent walls.
    island, island_incidence = first_island_hit(origins[None], rays[None],
        LIMITS[:, None, :2], LIMITS[:, None, 2:])
    first_inner = island < outer[None]
    distance = np.minimum(island, outer[None])
    incidence = np.where(first_inner, island_incidence, outer_incidence[None])
    residual = abs(distance-ranges[None])
    matches = (residual <= .035+.023/np.maximum(incidence, .30)) & (incidence >= .32)
    outer_returns = (abs(outer-ranges)*outer_incidence <= .047) & (outer_incidence >= .32)

    face_votes, cutoff_votes, model_votes, clearance_votes = [], [], [], []
    for side, (axis, sign) in enumerate(zip(AXIS, SIGN)):
        wall = 0. if sign > 0 else 3.
        gap = (points[:, axis]-wall)*sign
        along = points[:, 1-axis]
        scanner_gap = (origins[:, axis]-wall)*sign
        normal = rays[:, axis]*sign
        core = (along >= 1.07) & (along <= 1.93) & (normal > .33) & (gap-scanner_gap > .02)
        close_mask = core & (abs(gap-.6) <= .050)
        wide_mask = core & (abs(gap-1.) <= .050)
        close_face = coherent(close_mask, rays, points)
        wide_face = coherent(wide_mask, rays, points)
        face_votes.append(signed_vote(close_face, wide_face))

        # The end of the perpendicular face also reveals an extension. This
        # strip belongs exclusively to the close-side hypotheses.
        perpendicular = (abs(rays[:, 1-axis])>.32) & (np.min(abs(along[:, None]-[.6,1.,2.,2.4]), axis=1)<.045)
        extension = perpendicular & (gap>.65) & (gap<.93)
        extra = coherent(extension, rays, points)
        lo, hi = np.array([1.07, 1.07]), np.array([1.93, 1.93])
        lo[axis], hi[axis] = sorted((wall+sign*.645, wall+sign*.94))
        crossed, _ = first_island_hit(origins, rays, lo, hi)
        through_mask = outer_returns & (ranges-crossed>.12)
        through = coherent(through_mask, rays, points)
        cutoff_votes.append(signed_vote(close_face or extra, wide_face or through))
        if require_clearance:
            # A ray clearing the near edge of a 600 mm wall provides only
            # partial clearance. Check a deeper plane with 55 mm beyond it.
            depth = INSIDE_CLEARANCE_GAP_M
            lo[axis] = hi[axis] = wall+sign*depth
            deep, _ = first_island_hit(origins, rays, lo, hi)
            # A finite echo beyond the witness can also come from a different
            # inner face. The layout vote still has to agree independently.
            clears_mask = ranges-deep>.055
            obstruction_mask = core & (gap >= .48) & (gap < depth-.01)
            clears = coherent(clears_mask, rays, points)
            obstruction = coherent(obstruction_mask, rays, points)
            clearance_votes.append(bool(wide_face or clears) and not obstruction)

        close = LAYOUTS[:, side] == .6
        supports_close = np.any(matches[close] & first_inner[close], axis=0) & (residual[~close].min(axis=0) >= .145)
        supports_wide = np.any(matches[~close], axis=0) & (residual[close].min(axis=0) >= .145)
        model_close = coherent(supports_close, rays, points)
        model_wide = coherent(supports_wide, rays, points)
        model_votes.append(signed_vote(model_close, model_wide))
        if diagnostics is not None:
            groups = {
                "close_face": (close_mask, close_face), "wide_face": (wide_mask, wide_face),
                "extension": (extension, extra), "through": (through_mask, through),
                "model_close": (supports_close, model_close), "model_wide": (supports_wide, model_wide),
            }
            if require_clearance:
                groups.update(clears=(clears_mask, clears), obstruction=(obstruction_mask, obstruction))
            diagnostics[SECTIONS[side]] = groups
    cutoff, model = np.asarray(cutoff_votes), np.asarray(model_votes)
    combined = np.where(cutoff*model<0, 0, np.where(cutoff, cutoff, model))
    if require_clearance:
        combined = np.where((combined == -1) & ~np.asarray(clearance_votes), 0, combined)
    return np.asarray((face_votes, cutoff, model, combined), dtype=np.int8)


class LayoutEvidence:
    """Publish at most one vote per accepted physical sweep."""

    def __init__(self):
        self.recent = {section: deque(maxlen=5) for section in SECTIONS}
        self.published = {}
        self.last_source_t = -math.inf

    def update(self, source_t, available_t, votes):
        if not (self.last_source_t < source_t <= available_t and available_t-source_t <= .25):
            return False
        self.last_source_t = source_t
        for section, value in zip(SECTIONS, votes):
            window = self.recent[section]
            while window and source_t - window[0][0] > .42:
                window.popleft()
            if value and any(old == -value for _, old in window):
                window.clear()
            previous = self.published.get(section, {})
            if value and value == -previous.get("vote", 0):
                # A contradiction takes away permission before another
                # turn can be armed. Zero means the sweep had no sightline.
                self.published.pop(section)
                window.clear()
            window.append((source_t, value))
            if (value == -1 and sum(vote == -1 for _, vote in window) >= 3
                    or value == 1 and sum(vote == 1 and source_t-stamp <= .29
                                          for stamp, vote in list(window)[-3:]) >= 2):
                if self.published.get(section, {}).get("vote") != value:
                    self.published[section] = {
                        "vote": int(value), "classification": "far" if value == -1 else "close",
                        "confirmed_source_t": source_t, "confirmed_available_t": available_t,
                    }
        return True

    def snapshot(self):
        return {"sections": {name: dict(item) for name, item in self.published.items()}}


