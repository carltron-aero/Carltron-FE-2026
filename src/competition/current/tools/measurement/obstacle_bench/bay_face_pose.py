"""Local LiDAR heading and translation from visible, known boundary faces."""

import math

import numpy as np


def fit_visible_bay_pose(points, pose, bay):
    left, right, depth = bay
    # The Obstacle geometry has a centered 1 m island. Trim endpoints of
    # wall segments to exclude corners, dividers and sign footprints.
    faces = (
        ('bay_left', 0, left, .028, depth-.012, .055),
        ('bay_right', 0, right, .028, depth-.012, .055),
        ('outer_south', 1, 0., .08, 2.92, .16),
        ('outer_west', 0, 0., .07, 2.93, .22),
        ('outer_east', 0, 3., .07, 2.93, .22),
        ('outer_north', 1, 3., .07, 2.93, .22),
        ('island_south', 1, 1., 1.07, 1.93, .25),
    )
    observations = []
    for name, axis, face, lo, hi, minimum_span in faces:
        cross, along = points[:,axis], points[:,1-axis]
        band = (abs(cross-face) <= .028) & (lo <= along) & (along <= hi)
        if int(band.sum()) < 8:
            continue
        u, v = along[band], cross[band]-face
        span = float(np.ptp(u))
        if span < minimum_span:
            continue
        slope, intercept = np.polyfit(u,v,1)
        residual = float(np.percentile(abs(v-slope*u-intercept),80))
        if residual > .012 or abs(slope) > .09:
            continue
        angle = math.atan(float(slope))*(1 if axis == 1 else -1)
        lever = float(np.median(u))-pose[1-axis]
        observations.append((name, axis, float(np.median(v)), lever, angle, residual, span))
    # Preserve the measured yaw reference when the island disagrees with
    # correctly supported outer faces. The island can still constrain y alone.
    headings = [row for row in observations if row[0].startswith('outer_')]
    headings = headings or [row for row in observations if row[0]=='island_south']
    headings = headings or observations
    if not headings:
        return None
    angle = float(np.median([row[4] for row in headings]))
    yaw_sigma = max(math.radians(.4), max(abs(row[4]-angle) for row in headings),
                    min((.002+row[5])/(3*row[6]) for row in headings))
    corrections = []
    sigmas = []
    used = []
    for axis in (0,1):
        rows = [row for row in observations if row[1]==axis]
        if not rows:
            return None
        reference = rows[0]
        if axis == 0:
            reference = next((row for row in rows if row[0]=='bay_right'), reference)
        estimate = lambda r: -r[2] + angle*r[3]*(1 if axis == 1 else -1)
        base = estimate(reference)
        support = [row for row in rows if abs(estimate(row)-base) <= .020]
        weights = [1/max(.005, row[5]+abs(row[3])*yaw_sigma)**2 for row in support]
        correction = float(np.average([estimate(row) for row in support],weights=weights))
        uncertainty = max(.006, math.sqrt(1/sum(weights)),
                          max(abs(estimate(row)-correction) for row in support))
        corrections.append(correction)
        sigmas.append(uncertainty)
        used.extend(row[0] for row in support)
    if math.hypot(*corrections) > .045 or yaw_sigma > math.radians(2.) or max(sigmas) > .025:
        return None
    return dict(pose=(pose[0]+corrections[0],pose[1]+corrections[1],pose[2]-angle),
                sigma_m=math.hypot(*sigmas), yaw_sigma_rad=yaw_sigma, faces=used)
