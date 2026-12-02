"""Replay a square sign's visible faces and common upper edge."""

import math

import numpy as np

from score_survey_frames import depth_projection, rotation
from analyze_obstacle_height import FY
from sign_height_observation import height_class
from survey_perception_models import LENS_HEIGHT, U, V


HALF_WIDTH = .025
# The translation absorbs small pose and range offsets. Sign height is not a
# fitting input, and the search never leaves the 20 cm return selection.
OFFSETS = np.stack(np.meshgrid(np.arange(-.08, .081, .01), np.arange(-.08, .081, .01)), axis=-1).reshape(-1, 2)
SIGN_SUPPORT_HEIGHT = (.010, .044)


def fit_depth_face(codes, axial, above, area, pose, goal, side, trace):
    forward, lateral, mount, yaw = depth_projection(pose, goal, side)
    if not .14 <= forward <= 1.75 or abs(lateral) > .70*forward+.04:
        return dict(reason="Slot outside calibrated view")
    pitch, roll = area["floor_coefficients"]
    vertical = V-pitch-roll*U
    height = LENS_HEIGHT+axial*vertical
    low, high = SIGN_SUPPORT_HEIGHT
    base_y, base_x = np.nonzero(above & (height >= low) & (height <= high))
    if len(base_x) < 8:
        return dict(reason="Too few low face returns")

    xy, heading = pose
    origin = xy+mount@rotation(heading)
    rays = np.column_stack((np.ones(100), U[0]))@rotation(heading+yaw)
    boxes = (goal-origin+OFFSETS)[:, None, None, :] + np.array([-HALF_WIDTH, HALF_WIDTH])[None, None, :, None]
    # Intersect each column with both vertical faces where the square is oblique.
    parallel = abs(rays) < 1e-10
    with np.errstate(divide="ignore", invalid="ignore"):
        crossing = boxes / rays[:, None, :]
    entry = np.where(parallel, -np.inf, np.min(crossing, axis=2)).max(axis=2)
    exit_ = np.where(parallel, np.inf, np.max(crossing, axis=2)).min(axis=2)
    outside = (parallel & ((boxes[:, :, 0] > 0) | (boxes[:, :, 1] < 0))).any(axis=2)
    visible = (entry > 0) & (exit_ > entry) & ~outside
    front = np.where(visible, entry, 0.)
    tolerance = .017+.015*forward
    base_error = abs(axial[base_y, base_x]-front[:, base_x])
    body_support = np.maximum(0., 1.-(base_error/tolerance)**2)*visible[:, base_x]
    widths = visible.sum(axis=1)
    base_rows = np.maximum(1., (high-low)*FY/forward)
    # Normalise by the expected visible area so a background plane spanning
    # many columns cannot win by providing more returns at the same height.
    covered = body_support.sum(axis=1)/np.maximum(3, widths)/base_rows
    score = np.minimum(covered, .9) + .25*covered - 1.35*np.linalg.norm(OFFSETS, axis=1)
    score[(widths < 3) | ((body_support > 0).sum(axis=1) < 8)] = -np.inf
    best = int(np.argmax(score))
    if score[best] < .25:
        return dict(reason="No square face supported near the slot")

    predicted = front[best]
    heights = LENS_HEIGHT+predicted*vertical
    base = above & (abs(axial-predicted) < tolerance) & (heights >= low) & (heights <= high)
    columns = np.flatnonzero(base.sum(axis=0) >= max(1, round(.27*base_rows)))
    if len(columns) < max(3, math.ceil(.50*widths[best])):
        return dict(reason="Insufficient face width")
    # Refine each ray from its own solid returns. A single common range would
    # turn the slant of a square near corner into an apparent change of height.
    fitted = np.array([np.median(axial[:, x][base[:, x]]) for x in columns])
    model_height = LENS_HEIGHT+vertical[:, columns]*fitted
    valid = (codes[:, columns] > 0) & (codes[:, columns] < 255)
    delta = axial[:, columns]-fitted
    body = above[:, columns] & (abs(delta) <= tolerance) & (model_height > .006)
    face_mask = np.zeros_like(above)
    edge_mask = face_mask.copy()
    clearing_mask = face_mask.copy()
    bounds = []
    for j, x in enumerate(columns):
        # Permit a short break within a face, including the horizontal band
        # of mixed depth codes that can otherwise split a tall sign in two.
        solid = body[:, j]
        bottom = int(np.flatnonzero(base[:, x])[-1])
        support = np.flatnonzero(solid[:bottom+1])
        if support.size < 3:
            continue
        gap = max(2, round(.020*FY/fitted[j])+1)
        breaks = np.flatnonzero(np.diff(support) > gap)
        top = int(support[breaks[-1]+1]) if breaks.size else int(support[0])
        if bottom-top < 2:
            continue
        face_mask[top:bottom+1, x] = solid[top:bottom+1]
        if top == 0 or model_height[top, j] < .035 or model_height[top, j] > .185:
            continue
        above_rows = np.arange(max(0, top-3), top)
        clear = above_rows[valid[above_rows, j] & (delta[above_rows, j] > tolerance*1.25)]
        if not clear.size or solid[max(0, top-2):top].any():
            continue
        edge_mask[top, x] = True
        clearing_mask[clear[-1], x] = True
        bounds.append((top, int(x), model_height[top, j], model_height[top-1, j]))
    trace.update(fit_face=face_mask, fit_edge=edge_mask, fit_clear=clearing_mask)
    diagnostic = dict(
        face_columns=len(columns), edge_columns=len(bounds),
        face_range_mm=np.round(np.quantile(fitted, [.15, .85])*1000).astype(int).tolist(),
        offset_mm=np.round(OFFSETS[best]*1000).astype(int).tolist(),
        range_m=float(math.hypot(forward, lateral)),
        obliquity_deg=abs(math.remainder(math.degrees(math.atan2(goal[1]-origin[1], goal[0]-origin[0])), 90.)),
    )
    if len(bounds) < max(3, math.ceil(.45*len(columns))):
        return dict(diagnostic, reason="Top lacks a clearing depth return")
    edges = np.asarray(bounds)
    midpoint = edges[:, 2:].mean(axis=1)
    med = float(np.median(midpoint))
    agreement = abs(midpoint-med) <= max(.011, 1.6*forward/FY)
    if agreement.sum() < max(3, math.ceil(.65*len(bounds))):
        return dict(diagnostic, reason="Top varies across the visible face")
    quantile = np.quantile(edges[agreement, 2:], [.15, .85], axis=0)
    low, high = float(quantile[0, 0]), float(quantile[1, 1])
    # The bracket reflects pixel rows. The vote also includes a floor and
    # axial range error budget, so a clean edge can still be unclassified.
    allowance = .005+.016*abs(med-LENS_HEIGHT)/forward
    top_m = float(np.median(midpoint[agreement]))
    for edge in edges[~agreement]:
        edge_mask[int(edge[0]), int(edge[1])] = False
        clearing_mask[:, int(edge[1])] = False
    # A separate section of the same face above the fitted edge contradicts
    # the top. A range silhouette alone cannot bridge a larger dropout.
    above_edge = (model_height > high+.012) & (model_height <= .19)
    contradictory = (body & above_edge).sum(axis=0) >= 2
    if contradictory.sum() >= max(2, math.ceil(.30*len(columns))):
        return dict(diagnostic, reason="Face returns continue above edge")
    return dict(diagnostic, edge_columns=int(agreement.sum()), top_mm=top_m*1000, bracket_mm=[low*1000, high*1000],
                height_class=height_class(low-allowance, high+allowance))
