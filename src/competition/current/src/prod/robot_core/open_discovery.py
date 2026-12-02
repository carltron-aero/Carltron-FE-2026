"""Native Open corridor evidence, shared by the robot and offline replay."""

from collections import deque

import numpy as np

from . import open_layout as layout
from .open_wall_geometry import compare_walls, evidence_vote, MIN_SUPPORT_SPREAD_M, TIGHT_GEOMETRY


WIDE_MIN_BEARING_DEG = 3.5
WALL_HISTORY_S = .30
FACE_FIT_MARGIN_MM = 35.
MIN_FACE_SPAN_MM = 25.
NEAR_PLANES_MM = (600., 1000., 2000., 2400.)
MIN_EXTENSION_RETURNS = 5
EXTENSION_DEEP_MM = 820.
PLANE_FIT_MM = 22.
PLANE_WINDOW_S = .32
PLANE_HEADING_ALLOWANCE_DEG = 1.5
MAX_EXTENSION_BAND_MM = 42.
TWELVE_RETURN_POLICY = dict(minimum_support=12, minimum_sector=12, minimum_fraction=0.)


class FaceBounds:
    """Track wall planes supported by several bearings on repeated sweeps."""

    def __init__(self):
        self.history = [deque(maxlen=5) for _ in layout.SECTIONS]
        self.bounds = np.full(4, np.inf)

    def observe(self, origins, rays, ranges, diagnostics=None):
        points = origins+rays*ranges[:, None]
        fresh = np.full(4, np.nan)
        for side, (axis, sign) in enumerate(zip(layout.AXIS, layout.SIGN)):
            offset = 0. if sign > 0 else 3.
            gap = (points[:, axis]-offset)*sign
            along = points[:, 1-axis]
            expected = ((along >= 1.12) & (along <= 1.88) & (gap >= .42) & (gap <= 1.15)
                        & (rays[:, axis]*sign >= .42))
            if np.count_nonzero(expected) < 6:
                continue
            strong = []
            for plane in (.50, .60, .70, .80, .90, 1., 1.10):
                mask = expected & (abs(gap-plane) <= .057)
                if layout.coherent(mask, rays, points, min_bins=5, spread=.18):
                    strong.append((float(np.median(gap[mask])), mask))
            strong.sort(key=lambda pair: pair[0])
            if not strong or strong[-1][0]-strong[0][0] > .05:
                continue
            estimate, support = strong[-1]
            if diagnostics is not None:
                diagnostics[side] = np.flatnonzero(support)
            fresh[side] = estimate
            history = self.history[side]
            if history and abs(estimate-np.median(history)) > .07:
                history.clear()
                self.bounds[side] = np.inf
            history.append(estimate)
            if len(history) >= 3 and np.ptp(history) <= .045:
                self.bounds[side] = max(history)
        return fresh


class DiscoveryEvidence:
    """Initial three-of-five classification with an independent obstruction check."""

    def __init__(self):
        self.history = deque(maxlen=5)
        self.objections = deque(maxlen=3)
        self.last_source = -float('inf')
        self.classification = 0
        self.caution = False

    def update(self, source, ready, vote, obstruction):
        if not self.last_source < source <= ready or ready-source > .25:
            return False
        self.last_source = source
        self.objections.append((source, obstruction))
        opposed = sum(hit for at, hit in self.objections if source-at <= .29)
        if self.classification == -1 and opposed >= 2:
            self.classification = 0
            self.caution = True
            self.history.clear()
            return True
        self.history.append((source, 0 if obstruction and vote == -1 else vote))
        support = [v for at, v in self.history if source-at <= .42]
        if vote == 1 and support.count(1) >= 3:
            self.classification, self.caution = 1, False
        if vote == -1 and support.count(-1) >= 3 and opposed < 2 and not obstruction:
            self.classification, self.caution = -1, False
        return False


def bearing_span(rays, indices):
    if len(indices) < 2:
        return 0.
    selected = rays[indices]
    angles = np.sort(np.degrees(np.arctan2(selected[:, 1], selected[:, 0])))
    return 360.-float(np.diff(angles, append=angles[0]+360.).max())


def narrow_faces(points, side):
    """Sort positive narrow-only returns by plausible physical wall face."""
    axis, sign = layout.AXIS[side], layout.SIGN[side]
    gap = (points[:, axis]-(0. if sign > 0 else 3000.))*sign
    along = points[:, 1-axis]
    # Allow the nominal wall tolerance and projection uncertainty. A
    # perpendicular extension must still be outside the wide footprint.
    face = abs(gap-600.) <= 115.
    yield 0, gap[face], along[face]
    extension = (gap >= 465.) & (gap <= 950.)
    for index, plane in enumerate(NEAR_PLANES_MM, 1):
        close = extension & (abs(along-plane) <= 115.)
        yield index, along[close], gap[close]


def observations(scan, points, rays, side):
    if scan is None:
        return 0, False, ()
    counts = scan[1:3]
    spread = np.asarray(scan[11]) >= MIN_SUPPORT_SPREAD_M*1000
    angle = [bearing_span(rays, scan[i]) for i in (4, 5)]
    vote = evidence_vote(counts, spread & (np.asarray(angle) >= WIDE_MIN_BEARING_DEG),
                         scan[3], **TWELVE_RETURN_POLICY)
    block = counts[0] >= 12 and scan[9][0] > 0
    faces = tuple((index, normal, tangent) for index, normal, tangent in narrow_faces(points[scan[4]], side)
                  if len(normal))
    return vote, block, faces


class DiscoverySide:
    def __init__(self, minimum_wall_returns):
        self.evidence = DiscoveryEvidence()
        self.walls = deque()
        self.minimum_wall_returns = minimum_wall_returns
        self.last_wall = None

    def update(self, source, ready, observation):
        vote, block, faces = observation
        if not self.evidence.last_source < source <= ready or ready-source > .25:
            return False
        if faces:
            self.walls.append((source, faces))
        while self.walls and source-self.walls[0][0] > WALL_HISTORY_S:
            self.walls.popleft()
        wall = self.wall_confirmation() if self.minimum_wall_returns and faces else None
        if wall is not None and self.evidence.classification != -1:
            if vote == -1:
                vote = 0
            self.evidence.update(source, ready, vote, block)
            self.evidence.classification = 1
            self.evidence.caution = False
            self.last_wall = dict(ready_s=ready, **wall)
            return False
        return self.evidence.update(source, ready, vote, block)

    def wall_confirmation(self):
        if len(self.walls) < 2:
            return None
        for index in range(1+len(NEAR_PLANES_MM)):
            returns = [(stamp, normal, tangent) for stamp, faces in self.walls
                       for group, normal, tangent in faces if group == index]
            if len(returns) < 2:
                continue
            centre = np.median(np.concatenate([normal for _, normal, _ in returns]))
            fitted = [(stamp, tangent[abs(normal-centre) <= FACE_FIT_MARGIN_MM])
                      for stamp, normal, tangent in returns]
            fitted = [(stamp, tangent) for stamp, tangent in fitted if len(tangent)]
            if len(fitted) < 2:
                continue
            positions = np.concatenate([tangent for _, tangent in fitted])
            span = float(np.ptp(positions))
            # A near corner hit can corroborate a side face, but establish
            # the extension with at least one point beyond the 830 mm line.
            deep = index == 0 or float(positions.min()) <= layout.INSIDE_CLEARANCE_GAP_M*1000
            if deep and len(positions) >= self.minimum_wall_returns and span >= MIN_FACE_SPAN_MM:
                return dict(face=index, line_mm=float(centre), count=len(positions),
                            span_mm=span, source_s=[stamp for stamp, _ in fitted])
        return None


class AdjacentWalls:
    """Track the perpendicular faces using central returns from earlier sweeps."""

    def __init__(self):
        self.history = [[deque(maxlen=4) for _ in NEAR_PLANES_MM] for _ in range(2)]

    def planes(self, stamp):
        available = []
        for histories in self.history:
            stable = []
            for history in histories:
                values = [(offset, anchor) for source, offset, anchor in history if 0. < stamp-source <= PLANE_WINDOW_S]
                if len(values) >= 2 and np.ptp(np.asarray(values)[:, 0]) <= 26.:
                    stable.append(tuple(np.median(values, axis=0)))
            available.append(stable)
        return available

    def update(self, stamp, points, rays):
        for axis, histories in enumerate(self.history):
            normal, along = points[:, axis], points[:, 1-axis]
            central = (along >= 1100) & (along <= 1900) & (abs(rays[:, axis]) >= .23)
            if np.count_nonzero(central) < 12:
                continue
            for plane, history in zip(NEAR_PLANES_MM, histories, strict=True):
                good = central & (abs(normal-plane) <= 115.)
                if np.count_nonzero(good) < 12:
                    continue
                centre = float(np.median(normal[good]))
                fitted = good & (abs(normal-centre) <= PLANE_FIT_MM)
                if np.count_nonzero(fitted) >= 12 and np.ptp(along[fitted]) >= 160.:
                    if history and abs(centre-history[-1][1]) > 38.:
                        history.clear()
                    history.append((stamp, centre, float(np.median(along[fitted]))))


def extension_witness(points, rays, side, planes, *, extrapolate):
    """An echo deep in the extension and on an established neighboring face."""
    axis, sign = layout.AXIS[side], layout.SIGN[side]
    gap = (points[:, axis]-(0. if sign > 0 else 3000.))*sign
    normal = points[:, 1-axis]
    physical = (gap >= 465.) & (gap <= EXTENSION_DEEP_MM) & (abs(rays[:, 1-axis]) >= .24)
    along = points[:, axis]
    for plane, anchor in planes[1-axis]:
        if extrapolate:
            extra = abs(along-anchor)*np.tan(np.radians(PLANE_HEADING_ALLOWANCE_DEG))
            band = np.minimum(PLANE_FIT_MM+extra, MAX_EXTENSION_BAND_MM)
        else:
            band = PLANE_FIT_MM
        use = physical & (abs(normal-plane) <= band)
        count = int(np.count_nonzero(use))
        if count >= MIN_EXTENSION_RETURNS:
            return dict(plane_mm=plane, returns=count, gap_mm=float(np.max(gap[use])),
                        span_mm=float(np.ptp(gap[use])))
    return None


def clearance_witness(points, origins, rays, ranges, side, planes):
    """Require finite returns past an interior point where a narrow wall blocks them."""
    axis, sign = layout.AXIS[side], layout.SIGN[side]
    axial = rays[:, axis]*sign
    origin_gap = (origins[:, axis]-(0. if sign > 0 else 3000.))*sign
    t = np.divide(830.-origin_gap, axial, out=np.zeros_like(axial), where=axial > .25)
    along = origins[:, 1-axis]+t*rays[:, 1-axis]
    lower = next((p for p, _ in planes[1-axis] if p < 1500.), 1100.)
    upper = next((p for p, _ in planes[1-axis] if p > 1500.), 1900.)
    support = np.flatnonzero((t > 0.) & (ranges-t >= 65.) & (along > lower+60.) & (along < upper-60.))
    return (len(support) >= 12 and np.ptp(points[support], axis=0).max() >= 120.
            and bearing_span(rays, support) >= 3.5)


class MarginReplay:
    def __init__(self, use_extension, *, extrapolate=True, clear_beam=False, record_trace=True):
        self.use_extension = use_extension
        self.extrapolate = extrapolate
        self.clear_beam = clear_beam
        self.sides = [DiscoverySide(5) for _ in layout.SECTIONS]
        self.last_source = -float('inf')
        self.planes = AdjacentWalls()
        self.traces = [[] for _ in layout.SECTIONS]
        self.record_trace = record_trace

    def update(self, source, ready, points, origins, rays, ranges, sweep_observations):
        if not self.last_source < source <= ready or ready-source > .25:
            return
        self.last_source = source
        planes = self.planes.planes(source) if self.use_extension else [[], []]
        for side, (state, (vote, block, faces)) in enumerate(zip(self.sides, sweep_observations, strict=True)):
            proof = (extension_witness(points, rays, side, planes, extrapolate=self.extrapolate)
                     if state.evidence.classification == 0 else None)
            if (self.clear_beam and not vote and not block and not proof and state.evidence.classification == 0
                    and clearance_witness(points, origins, rays, ranges, side, planes)):
                vote = -1
            rejected = state.update(source, ready, (0 if proof and vote == -1 else vote, block, faces))
            if proof and state.evidence.classification == 0 and not state.evidence.caution:
                state.evidence.classification = 1
                state.last_wall = dict(ready_s=ready, kind='extension of tracked wall', **proof)
            if self.record_trace:
                self.traces[side].append((ready, state.evidence.classification, rejected, state.last_wall))
        if self.use_extension:
            self.planes.update(source, points, rays)


def replay_scan(source, ready, origins, rays, ranges, profiles, face_bounds):
    face_bounds.observe(origins, rays, ranges)
    diag = []
    compare_walls(origins, rays, ranges, face_bounds, profile=TIGHT_GEOMETRY, diagnostics=diag)
    points = 1000*(origins+rays*ranges[:, None])
    sweep_observations = [observations(scan, points, rays, side) for side, scan in enumerate(diag)]
    for profile in profiles.values():
        profile.update(source, ready, points, 1000*origins, rays, 1000*ranges, sweep_observations)


def stationary_face_votes(origins, rays, ranges):
    """Recognize a measured island face while the sensor is stationary."""
    points = origins+rays*ranges[:, None]
    votes = []
    for axis, sign in zip(layout.AXIS, layout.SIGN, strict=True):
        distance = points[:, axis] if sign > 0 else 3.-points[:, axis]
        along = points[:, 1-axis]
        face = (along > 1.055) & (along < 1.945) & (abs(rays[:, axis]) >= .50)
        support = []
        for width in (.6, 1.):
            hits = along[face & (abs(distance-width) <= .035)]
            support.append(len(hits) >= 12 and np.ptp(hits) >= .24)
        votes.append(layout.signed_vote(*support))
    return votes
