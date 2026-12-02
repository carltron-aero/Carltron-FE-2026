"""Measure depth height bands in the image width supported by the lower face."""

import math

import cv2
import numpy as np

from analyze_obstacle_height import FX, FY
from native_slot_kernels import face as native_face, face_bands
from survey_perception_models import LENS_HEIGHT, U, V, rotation


def small_median(values):
    low, high = (len(values)-1)//2, len(values)//2
    selected = np.partition(values, (low, high))
    return float((selected[low]+selected[high])*.5)


def lower_face(axial, height, candidates, expected_range, *, fast=False):
    """Locate a narrow and coherent lower face before interpreting its top."""
    lower = candidates & (height >= .008) & (height <= .052)
    rows, columns = np.nonzero(lower)
    if len(rows) < 5:
        return None
    y0, y1 = rows.min(), rows.max()+1
    x0, x1 = columns.min(), columns.max()+1
    window = np.s_[y0:y1, x0:x1]
    width = .026+.035*expected_range
    depths = axial[lower]
    if fast:
        indices = (len(depths)-1)*np.array([.04,.96])
        below, above = indices.astype(int), np.ceil(indices).astype(int)
        selected = np.partition(depths, np.r_[below,above])
        fraction = indices-below
        low, high = np.where(fraction < .5, selected[below]+fraction*(selected[above]-selected[below]),
                             selected[above]-(1-fraction)*(selected[above]-selected[below]))
    else:
        low, high = np.quantile(depths, [.04, .96])
    best = None
    for centre in np.arange(low, high+.6*width, width):
        close = lower[window] & (abs(axial[window]-centre) <= width)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(close.astype(np.uint8), connectivity=8)
        for label in range(1, count):
            left, top, columns_wide, rows_high, pixels = stats[label]
            if pixels < 5 or columns_wide < 2 or rows_high < 2:
                continue
            if pixels < .50*columns_wide*rows_high:
                continue
            face = np.s_[top:top+rows_high,left:left+columns_wide]
            body = labels[face] == label
            values = axial[window][face][body]
            depth = small_median(values) if fast else float(np.median(values))
            face_width = columns_wide*depth/FX
            if not .015 <= face_width <= .105:
                continue
            line = slice(x0+left, x0+left+columns_wide)
            flanks = np.r_[max(0, line.start-2):line.start, line.stop:min(100, line.stop+2)]
            backdrop = axial[y0+top:y0+top+rows_high, flanks]
            separated = np.mean((backdrop <= 0.) | (backdrop >= depth+.09)) if backdrop.size else 0.
            score = (min(1., pixels/14)*.47 + .25*pixels/(columns_wide*rows_high)
                     + .20*separated - 2.4*abs(face_width-.050)-.70*abs(depth-expected_range))
            if best is None or score > best[0]:
                best = score, depth, line, face, body
    if best is None:
        return None
    score, depth, line, face, body = best
    seed = np.zeros_like(lower)
    seed[window][face] = body
    return score, depth, line, seed


def side_separation(axial, valid, component, rows, start):
    """Check whether the upper component has lateral range edges of its own."""
    separated = []
    for y in rows:
        x = np.flatnonzero(component[y])+start
        if x.size < 2:
            continue
        depth = float(np.median(axial[y, x]))
        margins = [np.arange(max(0, x[0]-2), x[0]), np.arange(x[-1]+1, min(100, x[-1]+3))]
        if any(not cols.size for cols in margins):
            continue
        separated.append(min(np.mean(~valid[y, cols] | (axial[y, cols] >= depth+.045+.025*depth))
                             for cols in margins))
    return float(np.mean(separated)) if separated else 0.


def follow_face_width(eligible, seed, width, lower_start, *, fast=False):
    """Trace the measured width through the slot neighbourhood by image row."""
    if fast:
        cumulative = np.empty((eligible.shape[0],eligible.shape[1]+1),dtype=np.int16)
        cumulative[:,0] = 0
        np.cumsum(eligible,axis=1,dtype=np.int16,out=cumulative[:,1:])
        counts = cumulative[:,width:]-cumulative[:,:-width]
    else:
        widths = np.lib.stride_tricks.sliding_window_view(eligible, width, axis=1)
        counts = widths.sum(axis=-1)
    offsets = np.arange(counts.shape[1])
    # The projected lower-face width is a starting point. Let it shift a
    # few columns as the visible edge changes up the face.
    left = np.argmax(counts - .05*abs(offsets-lower_start), axis=1)
    x = np.arange(eligible.shape[1])
    corridor = (x >= left[:, None]) & (x < left[:, None]+width)
    inside = eligible & corridor
    rows = np.flatnonzero((inside[:, :-1] & inside[:, 1:]).any(axis=1))
    anchored = np.flatnonzero(seed[rows].any(axis=1))
    if not len(anchored):
        return None
    # Bridge a missing image row, including a row with a depth jump.
    # Each retained pixel has its own measured 3D position inside the ROI.
    breaks = np.flatnonzero(np.diff(rows) > 2)
    start = np.searchsorted(breaks, anchored[0])
    first = int(rows[breaks[start-1]+1] if start else rows[0])
    end = int(rows[breaks[start]] if start < len(breaks) else rows[-1])
    strong = rows[(rows >= first) & (rows <= end)]
    # Use a consecutive pair for the top. A fringe row can remain visible
    # above the supported silhouette, especially near a wall.
    adjacent = strong[:-1][np.diff(strong) == 1]
    if not len(adjacent):
        return None
    top = int(adjacent[0])
    row_mask = ((np.arange(len(eligible)) >= top) & (np.arange(len(eligible)) <= end))[:, None]
    return top, corridor, inside & row_mask


def face_location(span, distance, origin, heading, goal, slots):
    pixel = (span.start+span.stop-1)*.5
    lateral = distance*(49.5-pixel)/FX
    location = origin+np.array([distance, lateral])@rotation(heading)
    error = float(np.linalg.norm(location-goal))
    other = slots[np.linalg.norm(slots-goal, axis=1) > .001] if slots is not None else ()
    ambiguous = len(other) and float(np.min(np.linalg.norm(other-location, axis=1)))-error < .012
    return location, error, ambiguous


def weak_standard_band(level, top, width, measured, coverage, one_higher_column):
    return (level == 100 and .090 <= top <= .113 and width >= 5 and measured >= max(4, width-1)
            and coverage <= .22 and one_higher_column)


def compact_face(frame, above, seed, span, score, distance, forward, origin, heading, goal, slots,
                 *, measure_weak_standard=False, measure_repeated_standard=False, check_short_association=False,
                 check_short_background=False):
    # Use the same range for all rows of the projected height bands.
    scale = distance+.5*max(-.14, min(.14, forward-.025-distance))
    bands = face_bands(frame, above, seed, span, distance, scale, LENS_HEIGHT, FY)
    if bands is None:
        return dict(reason="No consistent face in the measured width")
    top, level, coverage, contrast, points, row, tall, clearing, measured, higher = bands
    width = span.stop-span.start
    location, error, ambiguous = face_location(span, distance, origin, heading, goal, slots)
    position = (score >= .38 and points >= 8 and error <= .185 and not ambiguous
                and span.start != 0 and span.stop != 100 and row > 1)
    narrow = level == 50 and distance < .75 and width*distance/FX < .030
    height_supported = tall if level == 150 else not higher and abs(top-level/1000) <= .017 and clearing >= 2
    label = {50:"short", 100:"standard", 150:"tall"}[int(level)]
    result = dict(height_class=label if position and not narrow and height_supported else None,
                  points=int(points), columns=width, position_supported=bool(position),
                  coverage=round(float(coverage), 3), score=round(float(score), 3),
                  clearing_columns=int(clearing), measured_clearing_columns=int(measured),
                  upper_separation=round(float(contrast), 3), offset_mm=np.round(1000*(location-goal)).astype(int).tolist())
    if (check_short_association or check_short_background) and level == 50 and abs(top-.050) <= .012 and row > 1 and not higher:
        if check_short_association and points >= 10 and clearing >= 3 and measured >= max(2, clearing-1):
            result['short_face_before_slot_check'] = True
        if check_short_background and points >= 12 and clearing >= 4 and measured == 0 and result['score'] >= .60:
            result['short_face_with_far_background'] = True
    if measure_weak_standard and position and higher < 0:
        result['weak_standard'] = weak_standard_band(level, top, width, measured, coverage, True)
        if (measure_repeated_standard and level == 100 and .093 <= top <= .108 and width >= 3
                and measured >= max(3, width-1) and coverage <= .12):
            result['repeated_standard_top'] = top
    return result


def depth_contrast_shape(codes, axial, above, area, origin, heading, goal, *, slots=None, trace=None, frame=None,
                         measure_weak_standard=False, measure_repeated_standard=False, check_short_association=False,
                         check_short_background=False):
    pitch, roll = area["floor_coefficients"]
    if frame is None:
        vertical = V-pitch-roll*U
        height = LENS_HEIGHT+axial*vertical
        valid = (codes > 0) & (codes < 255)
        ranged = np.where(valid, axial, 0.)
    else:
        vertical, height, valid, ranged = frame.vertical, frame.height, frame.valid, frame.ranged
    placement = frame.lower_face(above, area["target_forward_m"]) if frame is not None else None
    if placement is None:
        if frame is not None and frame.native_kernels is not None:
            placement = native_face(frame.native_kernels, ranged, height, above, area["target_forward_m"])
        else:
            placement = lower_face(ranged, height, above, area["target_forward_m"],
                                   fast=frame is not None and frame.fast_masks)
    if placement is None:
        return dict(reason="No coherent lower face in the slot neighbourhood")
    score, distance, span, seed = placement
    if frame is not None and frame.compact and trace is None:
        return compact_face(frame, above, seed, span, score, distance, area["target_forward_m"],
                            origin, heading, goal, slots, measure_weak_standard=measure_weak_standard,
                            measure_repeated_standard=measure_repeated_standard,
                            check_short_association=check_short_association,
                            check_short_background=check_short_background)
    width = int(span.stop-span.start)
    pad = min(4, max(1, math.ceil(width*.25)))
    columns = slice(max(0, span.start-pad), min(100, span.stop+pad))
    raw = axial[:, columns]
    # The lower returns can bend toward the sensor at the floor boundary.
    # Use the known slot range as a weak scale reference for the row bands.
    expected = area["target_forward_m"]-.025
    projection_range = distance+.5*np.clip(expected-distance, -.14, .14)
    projected = LENS_HEIGHT+projection_range*vertical[:, columns]
    offset = raw-distance
    known = valid[:, columns]
    inside = slice(span.start-columns.start, span.stop-columns.start)
    measured_height = height[:, columns]
    eligible = known & above[:, columns] & (measured_height >= .006) & (measured_height <= .180)
    followed = follow_face_width(eligible, seed[:, columns], width, inside.start,
                                 fast=bool(frame is not None and frame.fast_width))
    if followed is None:
        return dict(reason="No consistent face in the measured width")
    row, corridor, body = followed
    # The selected row and return heights come from the measured ranges.
    # Use a common range scale for the top edge to damp mixed-pixel bias.
    top_pixels = projected[row, body[row]]
    top = float((small_median(top_pixels) if frame is not None and frame.fast_masks else np.median(top_pixels))
                +.5*projection_range/FY)
    tall = body & (measured_height >= .111) & (measured_height <= .153)
    projected_upper = ((projected >= .111) & (projected <= .153)) & corridor
    tall_columns = int(np.count_nonzero(tall.any(axis=0)))
    coverage = min(1., tall.sum()/max(1, projected_upper.sum()))
    tall_count = int(tall.sum())
    measure_edges = (frame is None or not frame.fast_masks or trace is not None or
                     (.125 <= top <= .171 and tall_count >= 3 and tall_columns >= 2 and coverage >= .22))
    lateral_contrast = (side_separation(axial, valid, body, np.flatnonzero(tall.sum(axis=1) >= 2), columns.start)
                        if measure_edges else 0.)
    # A continuation into a farther wall can be connected in the image.
    # Require its upper rows to have their own lateral range boundaries.
    dense_upper = coverage >= .37
    clean_upper_edge = lateral_contrast >= .90 and coverage >= .22 and top >= .128
    tall_supported = (.125 <= top <= .171 and tall.sum() >= 3 and tall_columns >= 2
                      and lateral_contrast >= .50 and (dense_upper or clean_upper_edge))
    level = 150 if top >= .122 or tall_supported else 100 if top >= .075 else 50
    label = {50:"short", 100:"standard", 150:"tall"}[level]
    # In the clearance band, the sensor's maximum code supplies background
    # support alongside measured farther returns. Zero stays unknown.
    far = known & ~body & (offset >= .090+.10*distance)
    above_top = (projected >= top+.003) & (projected <= top+.044)
    measured_clear = far & above_top
    background_255 = np.zeros_like(measured_clear)
    background_255[:, inside] = ((codes[:, columns][:, inside] == 255)
                                 & above_top[:, inside])
    clear = measured_clear | background_255
    clearing_columns = int(np.count_nonzero(clear[:, inside].any(axis=0)))
    measured_columns = int(np.count_nonzero(measured_clear[:, inside].any(axis=0)))
    # Isolated returns cannot establish a taller face on their own. They can
    # prevent a shorter vote when they also lie in the plausible upper band.
    higher = (eligible & corridor & (projected >= top+.003) & (projected <= top+.060)
              & (measured_height >= level/1000+.025))
    location, target_distance, ambiguous = face_location(span, distance, origin, heading, goal, slots)
    clipped = span.start == 0 or span.stop == 100 or row <= 1
    narrow_short = level == 50 and distance < .75 and width*distance/FX < .030
    rules = [(score >= .38 and body.sum() >= 8, "Weak lower face"),
             (target_distance <= .185 and not ambiguous, "Face position ambiguous"),
             (not clipped, "Face clipped at the image edge"),
             (not narrow_short, "Short face too narrow in this view")]
    if level == 150:
        rules.append((tall_supported, "Weak or unseparated upper band"))
    else:
        rules.extend(((not higher.any(), "Higher measured returns"),
                      (abs(top-level/1000) <= .017 and clearing_columns >= 2, "Top or background unresolved")))
    reason = next((caption for ok, caption in rules if not ok), None)
    if frame is not None and trace is None:
        return dict(height_class=label if reason is None else None, points=int(body.sum()), columns=width,
                    position_supported=all(ok for ok, _ in rules[:3]),
                    weak_standard=(measure_weak_standard and reason == "Higher measured returns" and weak_standard_band(
                        level, top, width, measured_columns, coverage, np.count_nonzero(higher.any(axis=0)) == 1)),
                    coverage=round(float(coverage), 3), score=round(float(score), 3),
                    clearing_columns=clearing_columns, measured_clearing_columns=measured_columns,
                    upper_separation=round(lateral_contrast, 3),
                    offset_mm=np.round(1000*(location-goal)).astype(int).tolist())
    raw_top = float(np.median(measured_height[row, body[row]]+.5*raw[row, body[row]]/FY))
    # Use the measured width and range for both the outline and height bands.
    guides = []
    x = np.arange(span.start, span.stop)
    for mm in (0, 50, 100, 150):
        y = 50.-FY*(pitch+roll*U[0, x]+(mm/1000-LENS_HEIGHT)/projection_range)
        guides.append(dict(height_mm=mm, points=np.column_stack((x+.5, y)).round(2).tolist()))
    top_columns = np.flatnonzero(body[row])+columns.start
    top_line = [[int(x)+.5, row+.5] for x in (top_columns[0], top_columns[-1])]
    if trace is not None:
        trace["contrast_seed"] = seed
        for key, region in (("contrast_face", body), ("contrast_clear", measured_clear),
                            ("contrast_background_255", background_255), ("contrast_higher", higher)):
            trace[key] = np.zeros_like(above)
            trace[key][:, columns] = region
    bands = [(lo, hi, int((body & (measured_height >= lo/1000) & (measured_height < hi/1000)).sum()))
             for lo, hi in ((10, 50), (50, 100), (100, 150), (150, 180))]
    return dict(height_class=label if reason is None else None, reason=reason, candidate_mm=level, top_mm=round(1000*top, 1),
                raw_top_mm=round(1000*raw_top, 1),
                columns=width, width_mm=round(1000*width*distance/FX), band_counts=bands, points=int(body.sum()),
                range_mm=round(1000*distance), offset_mm=np.round(1000*(location-goal)).astype(int).tolist(),
                upper_columns=tall_columns, upper_pixels=int(tall.sum()), coverage=round(float(coverage), 3),
                upper_separation=round(lateral_contrast, 3),
                clearing_columns=clearing_columns, measured_clearing_columns=measured_columns,
                added_255_columns=clearing_columns-measured_columns, score=round(float(score), 3), guides=guides,
                top_line=top_line,
                ambiguous=bool(ambiguous), clipped=bool(clipped))
