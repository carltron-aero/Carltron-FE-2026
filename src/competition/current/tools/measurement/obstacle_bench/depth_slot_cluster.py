"""A depth-only slot observation from compact, connected 3D returns."""

import math

import cv2
import numpy as np

from survey_perception_models import LENS_HEIGHT, U, V, height_class
from analyze_obstacle_height import FX, FY


def slot_cluster(codes, axial, above, area, trace):
    forward = area["target_forward_m"]
    lateral = area["target_lateral_m"]
    if forward <= 0 or forward > 2.1 or abs(lateral) > .70*forward+.10:
        return dict(reason="Slot beyond depth image")
    pitch, roll = area["floor_coefficients"]
    elevation = V-pitch-roll*U
    height = LENS_HEIGHT+axial*elevation
    eligible = above & (height >= .008) & (height <= .22)
    ys, xs = np.nonzero(eligible)
    if len(ys) < 7:
        return dict(reason="Too few nearby returns", candidate_pixels=len(ys))
    window = np.s_[max(0, ys.min()-2):ys.max()+3, max(0, xs.min()-2):xs.max()+3]
    z, permitted = axial[window], eligible[window]
    # Split the 20 cm region into overlapping depth bands. Image adjacency
    # within a band bridges small holes while bounding depth drift to a wall.
    band = .022+.027*forward
    near, far = max(.06, forward-.17), forward+.11
    origin = (forward, lateral)
    best = None
    for depth in np.arange(near, far+.0001, band*.60):
        inside = permitted & (abs(z-depth) <= band)
        if inside.sum() < 7:
            continue
        gaps = 5 if forward < .42 else 3
        joined = cv2.morphologyEx(inside.astype("uint8"), cv2.MORPH_CLOSE, np.ones((gaps, 1), "uint8"))
        count, labels, stats, _ = cv2.connectedComponentsWithStats(joined, connectivity=8)
        for label in range(1, count):
            _, _, width_px, rows, samples = stats[label]
            width = width_px*depth/FX
            if samples < 7 or not .013 < width < .114 or rows*depth/FY < .029:
                continue
            measured = inside & (labels == label)
            if measured.sum() < 7:
                continue
            dx = float(np.median(z[measured]))-origin[0]
            dy = float(np.median((z*U[window])[measured]))-origin[1]
            separation = math.hypot(dx, dy)
            if separation > .127 or abs(dy-(lateral/forward)*dx) > .064:
                continue
            fill = measured.sum()/(width_px*rows)
            score = min(.95, fill)*min(1., samples/18) - 2.7*separation - 3.*abs(width-.050)
            if fill >= .35 and (best is None or score > best[0]):
                best = score, measured, separation, float(width)
    if best is None:
        return dict(reason="No compact cluster at the slot", candidate_pixels=len(ys))

    score, measured, separation, width = best
    core = np.zeros_like(eligible)
    core[window] = measured
    body = float(np.median(axial[core]))
    valid = (codes > 0) & (codes < 255)
    # Returns around the silhouette can be mixed with the background. Retain
    # those attached to the measured body, but project the edge at the body
    # range and keep the raw range as a source of uncertainty.
    expanded = cv2.dilate(core.astype("uint8"), np.ones((3, 3), "uint8")).astype(bool)
    fringe = expanded & ~core & eligible & (abs(axial-body) <= band+max(.021, .024*forward))
    trace.update(cluster_core=core, cluster_fringe=fringe)
    size = int(core.sum())
    observation = dict(presence="supported" if score >= .38 else "candidate", score=round(float(score), 3),
                       pixels=size, fringe_pixels=int(fringe.sum()), width_mm=round(width*1000),
                       range_mm=round(body*1000), slot_distance_mm=round(separation*1000))

    yy, xx = np.nonzero(core)
    if min(yy) <= 1 or min(xx) == 0 or max(xx) == 99:
        return dict(observation, reason="Depth cluster clipped at image edge")
    contour = np.zeros_like(core)
    tops, raw_tops = [], []
    free_above = 0
    columns = np.flatnonzero(core.sum(axis=0) >= 2)
    # Outer rays often contain only the curved shoulder of the silhouette.
    # Retain them for presence and measure the top on the interior rays.
    if len(columns) >= 8:
        inset = len(columns)//7
        columns = columns[inset:-inset]
    for x in columns:
        rows = np.flatnonzero(core[:, x])
        face_depth = float(np.median(axial[rows, x]))
        top = int(rows[0])
        if top > 0 and fringe[top-1, x]:
            top -= 1
        contour[top, x] = True
        tops.append(LENS_HEIGHT+(elevation[top, x]+.45/FY)*face_depth)
        raw_tops.append(height[top, x])
        clear_rows = np.arange(max(0, top-4), top)
        far = valid[clear_rows, x] & (axial[clear_rows, x] > face_depth+band+.02)
        free_above += bool(far.any())
    trace["cluster_edge"] = contour
    if len(tops) < 2:
        return dict(observation, reason="Too few columns for height")
    if min(tops) < .028 or max(tops) > .21:
        return dict(observation, reason="Upper contour outside sign height range")
    top = float(np.median(tops))
    low, high = np.quantile(tops, [.20, .80])
    error = .004+body/FY*.58
    # Evidence of a taller connected face rules out a short height even if a
    # depth break makes the lower portion look like its own component.
    upper = eligible & (height >= high+.018) & (abs(axial-body) <= band+.015)
    upper &= (np.arange(100) >= min(xx)-1) & (np.arange(100) <= max(xx)+1)
    upper_continues = upper.sum() >= max(3, math.ceil(len(columns)*.75))
    vote = height_class(low-error, high+error)
    if upper_continues or (vote in ("short", "tall") and free_above < max(2, math.ceil(len(columns)*.40))):
        vote = None
    return dict(observation, top_mm=round(top*1000, 1), interval_mm=[round((low-error)*1000, 1), round((high+error)*1000, 1)],
                raw_edge_mm=round(float(np.median(raw_tops))*1000, 1), height_class=vote,
                edge_columns=len(tops), clearing_columns=int(free_above), upper_returns=int(upper.sum()))
