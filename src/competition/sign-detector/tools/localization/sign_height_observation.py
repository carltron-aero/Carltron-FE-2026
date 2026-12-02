"""Estimate a traffic-sign top from a nominated slot in a native fisheye frame."""

from dataclasses import dataclass

import cv2
import numpy as np
from optics import project


HEIGHTS = np.arange(0, .1901, .0025)


@dataclass(frozen=True)
class ErrorBudget:
    pixels: float = 3.0
    range_m: float = .030
    camera_height_m: float = .006


def height_class(low, high):
    if 0 < low <= high < .075:
        return 'short'
    if .075 < low <= high < .125:
        return 'standard'
    if .125 < low <= high <= HEIGHTS[-1]:
        return 'tall'
    return None


def rgb_sample_visibility(pixels, support, image_shape=(1100, 1100)):
    ellipse = support['ellipse_diagnostic']
    delta = pixels - np.asarray(ellipse['centre_px'])
    angle = np.deg2rad(ellipse['angle_deg'])
    c, s = np.cos(angle), np.sin(angle)
    axes = np.asarray(ellipse['diameters_px']) / 2 - support['uncertain_band_px']
    radius_sq = ((c * delta[..., 0] + s * delta[..., 1]) / axes[0])**2
    radius_sq += ((-s * delta[..., 0] + c * delta[..., 1]) / axes[1])**2
    x, y = np.moveaxis(pixels, -1, 0)
    outside_edge = ~((radius_sq < 1) & (x >= 1) & (y >= 1) & (x < image_shape[1]-2) & (y < image_shape[0]-2))
    cap = support.get('inner_cap')
    behind_cap = np.zeros_like(outside_edge)
    if cap:
        dx, dy = np.moveaxis(pixels-np.asarray(cap['centre_px']), -1, 0)
        radii = np.asarray(cap['radii_px'])
        theta = (np.degrees(np.arctan2(dy, dx))-cap['first_angle_deg']) % 360
        boundary = np.interp(theta, np.arange(len(radii)+1)*cap['step_deg'], np.r_[radii, radii[0]])
        behind_cap = np.hypot(dx, dy) < boundary+cap['margin_px']
    return outside_edge, behind_cap


def sample_rgb(rgb, pixels, support):
    outside_edge, behind_cap = rgb_sample_visibility(pixels, support, rgb.shape)
    x, y = np.moveaxis(pixels, -1, 0)
    sampled = cv2.remap(rgb, x.astype(np.float32), y.astype(np.float32), cv2.INTER_LINEAR)
    return sampled, ~(outside_edge | behind_cap)


def colour_scores(sampled):
    r, g, b = np.moveaxis(sampled.astype(np.float64), -1, 0)
    light = np.maximum(65, np.maximum(np.maximum(r, g), b))
    red = np.minimum(r - g, r - b) / light
    green = np.minimum(g - r, g - b) / light
    return np.stack((red, green), axis=-1)


def sample_colours(rgb, pixels, support):
    sampled, valid = sample_rgb(rgb, pixels, support)
    return colour_scores(sampled), valid


def top_edges(score, valid):
    coloured = (score >= .12) & valid
    transitions = np.flatnonzero(coloured[:-1] & ~coloured[1:])
    edges = []
    for end in transitions:
        below = coloured[max(0, end - 11):end + 1]
        above = (~coloured & valid)[end + 1:end + 7]
        if len(below) != 12 or below.sum() < 10 or len(above) != 6 or above.sum() < 5:
            continue
        plateau = np.median(score[end - 11:end - 3])
        background = np.median(score[end + 2:end + 6])
        target = max(.12, (plateau + background) / 2)
        samples = np.arange(end - 5, end + 2)
        candidates = samples[(score[samples] >= target) & (score[samples + 1] < target)]
        if not len(candidates):
            continue
        crossing = candidates[-1]
        fraction = (score[crossing] - target) / (score[crossing] - score[crossing + 1])
        edges.append(HEIGHTS[crossing] + fraction * (HEIGHTS[crossing + 1] - HEIGHTS[crossing]))
    return edges


def near_face(distances, centre, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    axes = np.array([[c, -s], [s, c]])
    local = distances @ axes
    origin = centre @ axes
    with np.errstate(divide='ignore', invalid='ignore'):
        entries = (origin - .025) / local
        exits = (origin + .025) / local
    ranges = np.minimum(entries, exits).max(axis=1)
    far = np.maximum(entries, exits).min(axis=1)
    assert np.all(np.isfinite(ranges) & (ranges > 0) & (far >= ranges))
    return ranges


def projected_columns(horizontal, heights, calibration):
    p = np.asarray(calibration['parameters'])
    camera_z = calibration['fixed_height_m']
    ground = np.broadcast_to(horizontal, (len(heights), *horizontal.shape))
    z = np.broadcast_to((heights - camera_z)[:, None, None], (*ground.shape[:-1], 1))
    return project(np.concatenate((ground, z), axis=-1), p, calibration['model'])


def estimate(rgb, calibration, centre_xy_m, square_yaw_rad, budget=ErrorBudget(), *, maximum_range_m=1.25, trace=None):
    if rgb.shape != (1100, 1100, 3) or rgb.dtype != np.uint8:
        raise ValueError('Expected native 1100 × 1100 uint8 RGB for this calibration.')
    centre = np.asarray(centre_xy_m, dtype=float)
    if centre.shape != (2,) or not np.all(np.isfinite(centre)) or not np.isfinite(square_yaw_rad):
        raise ValueError('Expected finite target centre and square yaw in camera ground coordinates.')
    distance = float(np.linalg.norm(centre))
    if distance < .18 or distance > maximum_range_m:
        return {'status': 'range_outside_experiment'}
    bearing = np.arctan2(centre[1], centre[0])
    span = np.arctan2(.025, distance)
    core_angles = bearing + np.linspace(-.52, .52, 9) * span
    core_directions = np.column_stack((np.cos(core_angles), np.sin(core_angles)))
    ranges = near_face(core_directions, centre, square_yaw_rad)
    core = ranges[:, None] * core_directions
    flank_angles = bearing + np.array([-1.95, 1.95]) * span
    flanks = np.column_stack((np.cos(flank_angles), np.sin(flank_angles))) * np.median(ranges)
    pixels = projected_columns(np.vstack((core, flanks)), HEIGHTS, calibration)
    colours, valid = sample_colours(rgb, pixels, calibration['image_support'])
    background = np.maximum(0, colours[:, -2:, :].max(axis=1))
    scores = colours[:, :len(core), :] - background[:, None, :]
    valid_columns = valid[:, :len(core)] & valid[:, -2:].all(axis=1)[:, None]
    if trace is not None:
        trace.update(pixels=pixels, valid=valid, scores=scores, usable=valid_columns, heights=HEIGHTS)

    hypotheses = []
    for label, colour in enumerate(('red', 'green')):
        edges = [(index, edge[0]) for index in range(len(core))
                 if len(edge := top_edges(scores[:, index, label], valid_columns[:, index])) == 1]
        if len(edges) < 5:
            continue
        median = np.median([value for _, value in edges])
        inliers = [(index, value) for index, value in edges if abs(value - median) <= .012]
        if len(inliers) < 5:
            continue
        hypotheses.append((colour, inliers))
    if len(hypotheses) != 1:
        return {'status': 'no_qualified_top' if not hypotheses else 'ambiguous_colour'}
    colour, inliers = hypotheses[0]
    top = np.array([value for _, value in inliers])
    picked = np.array([index for index, _ in inliers])
    centre_height = float(np.median(top))
    differential = np.linalg.norm(np.diff(projected_columns(core[picked],
                                  np.array([centre_height - .005, centre_height + .005]), calibration), axis=0), axis=2)
    metres_per_pixel = .010 / float(differential.min())
    z = calibration['fixed_height_m']
    padding = (budget.pixels * metres_per_pixel + budget.range_m * float(abs(top - z).max()) / float(ranges.min())
               + budget.camera_height_m + .00125)
    low, high = float(top.min()) - padding, float(top.max()) + padding
    best_class = height_class(low, high)
    top_pixels = projected_columns(core[picked], np.array([centre_height]), calibration)[0]
    if trace is not None:
        trace['top_pixels'] = top_pixels
    return {'status': 'height_class' if best_class else 'height_interval_ambiguous',
            'colour': colour, 'height_m': centre_height, 'interval_m': [low, high], 'class': best_class,
            'top_pixel': np.median(top_pixels, axis=0).tolist(),
            'support_columns': len(inliers), 'metres_per_pixel': metres_per_pixel}
