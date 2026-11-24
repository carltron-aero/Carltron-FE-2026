"""Find independent wall-normal observations from coherent near-field returns."""
import numpy as np

from lidar_otos_causal_core import WALLS, rotate


def observe(points, prior, sensor_x_m=.0975):
    """Return a normal-distance estimate for each well-observed outer-wall axis."""
    rotated = rotate(points, prior[2])
    world = rotated + prior[:2]
    rays = rotated - rotate(np.array([sensor_x_m,0.]), prior[2])
    ray_lengths = np.linalg.norm(rays, axis=1)
    observations = {}
    for x0, y0, x1, y1 in WALLS[:4]:
        axis = int(y0 == y1)
        along = 1-axis
        start, stop = (x0, x1) if axis == 1 else (y0, y1)
        coordinate = y0 if axis == 1 else x0
        normal = world[:, axis]-coordinate
        # A narrow incidence cone avoids the grazing beams whose apparent
        # wall position depends strongly on heading and range calibration.
        visible = (abs(rays[:,axis]) >= .866*ray_lengths) & (abs(normal) <= .05) & (world[:, along] > min(start, stop)+.10) & (
            world[:, along] < max(start, stop)-.10)
        if np.count_nonzero(visible) < 24:
            continue
        residual = normal[visible]
        positions = rotated[visible, along]
        design = np.column_stack((np.ones(len(positions)), positions))
        weights = np.ones(len(positions))
        for _ in range(3):
            shift, slope = np.linalg.lstsq(design*weights[:,None], residual*weights, rcond=None)[0]
            error = abs(residual-design@[shift,slope])
            weights = np.sqrt(np.minimum(1.,.006/np.maximum(error,1e-8)))
        inliers = error <= .008
        if np.count_nonzero(inliers) < 24 or inliers.mean() < .80:
            continue
        span = float(np.diff(np.percentile(positions[inliers], [10,90]))[0])
        spread = float(np.median(error))
        if span < .075 or spread > .004 or abs(shift) > .04 or abs(slope) > .10:
            continue
        if axis not in observations or observations[axis]['span_m'] < span:
            observations[axis] = dict(position_m=float(prior[axis]-shift), span_m=span, spread_m=spread)
    return observations
