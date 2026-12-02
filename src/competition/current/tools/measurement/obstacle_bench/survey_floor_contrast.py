"""Inspect a nominated obstacle slot using the colour boundaries at the mat."""

import math

import numpy as np

from score_survey_frames import rotation
from sign_height_observation import colour_scores, near_face, projected_columns, sample_rgb


STEP_M = .005
LATERAL_STEP_M = .0025
BARRIER_HEIGHT_M = .10
HEIGHTS = np.arange(-.035, .181, STEP_M)
OFFSETS = np.arange(-.180, .1801, LATERAL_STEP_M)
BASE = (HEIGHTS >= -.0001) & (HEIGHTS <= .011)
MAT = (HEIGHTS >= -.0101) & (HEIGHTS <= .011)
GREEN_FACE = (HEIGHTS >= .0149) & (HEIGHTS <= .0451)
FLOOR_ROW = int(np.argmin(abs(HEIGHTS)))
CLASSES = ("short", "standard", "tall")
GREEN_MIN = .095


def box_distances(origin, directions, lower, upper):
    parallel = np.abs(directions) < 1e-10
    with np.errstate(divide="ignore", invalid="ignore"):
        ends = (np.array([lower, upper])-origin) / directions[:, None, :]
    entry = np.where(parallel, -np.inf, np.min(ends, axis=1)).max(axis=1)
    exit_ = np.where(parallel, np.inf, np.max(ends, axis=1)).min(axis=1)
    miss = (parallel & ((origin < lower) | (origin > upper))).any(axis=1) | (exit_ <= np.maximum(0., entry))
    return np.where(miss, np.inf, np.maximum(0., entry)), np.where(miss, np.inf, exit_)


def runs(mask):
    return np.flatnonzero(np.diff(np.r_[False, mask, False])).reshape(-1, 2)


def nominal_class(height, resolution):
    nominal = (.05, .10, .15)
    closest = int(np.argmin(abs(height-np.array(nominal))))
    error = abs(height-nominal[closest])
    return CLASSES[closest] if error <= .021 and (.025-error)*resolution >= 1.0 else None


def projected_line(pixels, columns, elevations):
    return np.round([[np.interp(height, HEIGHTS, pixels[:, col, axis]) for axis in (0, 1)]
                     for col, height in zip(range(columns.start, columns.stop), elevations)], 2).tolist()


def grow_face(strength, valid, mat, columns, pixels, minimum=.065, top_guard_rows=3):
    # Use the middle of the measured span so the blurred side edges cannot
    # shorten the face. Inspect every row above the base for a second patch.
    strength = strength[:, columns]
    body = np.median(strength[(HEIGHTS >= .010) & (HEIGHTS <= .030)], axis=0)
    level = np.maximum(minimum, body*.43)
    supported = (strength >= level) & valid[:, columns]
    support = supported.mean(axis=1)
    profile = support >= .55
    for start, end in runs(~profile):
        if start > 0 and end < len(profile) and end-start <= 2:
            profile[start:end] = True
    base_row = int(np.argmin(abs(HEIGHTS-.010)))
    face = next(((start, end) for start, end in runs(profile) if start <= base_row < end), None)
    if face is None:
        return dict(height_status="face_unresolved")
    start, end = face
    if end >= len(HEIGHTS) or valid[end:min(end+top_guard_rows, len(HEIGHTS)), columns].mean() < .80:
        return dict(height_status="top_outside_image")
    fraction = (support[end-1]-.55)/max(support[end-1]-support[end], 1e-6)
    top = HEIGHTS[end-1]+STEP_M*np.clip(fraction, 0., 1.)
    # Use a class candidate only with a supported lower face, observable space
    # beyond the edge and a top close to one of the three nominal heights.
    resolution = np.median(np.linalg.norm(pixels[end, columns]-pixels[end-1, columns], axis=1)) / STEP_M
    height_class = nominal_class(top, resolution)
    reappears = next((first+end for first, last in runs(profile[end:]) if last-first >= 3), None)
    if reappears is not None:
        return dict(height_status="colour_reappears", separated_edge_mm=round(float(top*1000), 1),
                    separated_edge_class=height_class, gap_end_mm=round(float(HEIGHTS[reappears]*1000), 1),
                    gap_width_px=round(float((HEIGHTS[reappears]-top)*resolution), 2),
                    separated_rows=(end, reappears))
    face = dict(top_mm=round(float(top*1000), 1), height_class=height_class,
                height_status="candidate" if height_class else "between_classes",
                face_rows=(int(start), int(end)), colour_score=round(float(np.median(strength[start:end])), 3))
    if start >= 2 and mat[max(0, start-3):start, columns].mean() >= .56:
        fraction = (.55-support[start-1])/max(support[start]-support[start-1], 1e-6)
        base = HEIGHTS[start-1]+STEP_M*np.clip(fraction, 0., 1.)
        if -.023 <= base <= .018:
            face.update(base_mm=round(float(base*1000), 1), span_mm=round(float((top-base)*1000), 1),
                        span_class=nominal_class(top-base, resolution))
    return face


def green_sign_strength(sampled):
    r, g, b = np.moveaxis(sampled.astype(float), -1, 0)
    # Green signs on this camera often have blue close to green. Require
    # a green hue and an absolute signal above the dark-pixel noise floor.
    opponent = (g-.5*(r+b))/np.maximum(65., np.maximum(np.maximum(r, g), b))
    usable = (g >= 36) & (g-r >= 5) & (g-b >= 1)
    return np.where(usable, opponent, 0.), opponent


def nearby_dark_samples(brightness, colours, valid, left, right):
    flanks = np.r_[np.arange(left.start, left.stop), np.arange(right.start, right.stop)]
    context = np.ix_((HEIGHTS >= .03) & (HEIGHTS <= .11), flanks)
    return context, (brightness[context] < 85) & (colours[context][:, :, 0] < .10) & valid[context]


def mat_levels(sampled, valid):
    r, g, b = np.moveaxis(sampled, -1, 0)
    brightness = (r.astype(np.float64)+g+b)/3.
    brightest = np.maximum(np.maximum(r, g), b)
    darkest = np.minimum(np.minimum(r, g), b)
    mat = (brightness > 95) & ((brightest-darkest) < .35*np.maximum(65, brightness)) & valid
    return brightness, mat


def eligible_base_runs(mask, offsets, search):
    for first, last in runs(mask):
        if (.035 <= (last-first)*LATERAL_STEP_M <= .084
                and abs((offsets[first]+offsets[last-1])*.5) <= search
                and first >= 6 and last+6 <= len(offsets)):
            yield first, last


def base_window(sampled, valid, near_slot, offsets, search, legacy_green):
    brightness, finite_mat = mat_levels(sampled, valid)
    colours = colour_scores(sampled)
    red = ((colours[:, :, 0] >= .13) & valid).mean(axis=0) >= .66
    mat_reference = None
    if legacy_green:
        other = ((colours[:, :, 1] >= .085) & valid).mean(axis=0) >= .66
    else:
        white_pixels = finite_mat[:, near_slot]
        white = brightness[:, near_slot][white_pixels]
        other = ()
        if len(white) >= 12:
            white_level = np.median(white)
            mat_reference = white_level, sampled[:, near_slot][white_pixels]
            other = ((brightness < .70*white_level) & valid).mean(axis=0) >= .66
    candidates = [span for mask in (red, other) for span in eligible_base_runs(mask, offsets, search)]
    if not candidates:
        return None
    return slice(min(first for first, _ in candidates)-6, max(last for _, last in candidates)+6), mat_reference


def sample_candidate_window(horizontal, tested, lens, sampler, base_pixels, base_rgb, base_valid):
    face_pixels = projected_columns(horizontal[tested], HEIGHTS[~BASE], lens)
    face_rgb, face_valid = sampler(face_pixels, lens["image_support"])
    shape = (len(HEIGHTS), face_pixels.shape[1])
    pixels = np.empty((*shape, 2), dtype=base_pixels.dtype)
    sampled = np.empty((*shape, 3), dtype=base_rgb.dtype)
    valid = np.empty(shape, dtype=bool)
    pixels[BASE], sampled[BASE], valid[BASE] = base_pixels[:, tested], base_rgb[:, tested], base_valid[:, tested]
    pixels[~BASE], sampled[~BASE], valid[~BASE] = face_pixels, face_rgb, face_valid
    return pixels, sampled, valid


def floor_contrast(image, lens, pose, goal, field_size, island, *, island_margin_m=.010, trace=None,
                   legacy_green=False, local_white=True, maximum_range_m=1.75, colour_only=False,
                   sampler=None, quick_reject=False):
    position, heading = pose
    turn = rotation(heading)
    camera = position + np.array([.0975+lens["parameters"][7], 0.]) @ turn
    centre = (goal-camera) @ turn.T
    distance = np.linalg.norm(centre)
    if not .18 <= distance <= maximum_range_m:
        return dict(status="outside_range")

    forward = centre/distance
    across = np.array([-forward[1], forward[0]])
    face_range = near_face(forward[None, :], centre, -heading)[0]
    # Widen the bearing search with range, while staying local to this slot.
    search = min(.100, .030+distance*math.tan(math.radians(2.5)))
    offsets = OFFSETS
    horizontal = face_range*forward + offsets[:, None]*across
    ranges = np.linalg.norm(horizontal, axis=1)
    directions = (horizontal @ turn) / ranges[:, None]
    island = np.asarray(island)
    inner, _ = box_distances(camera, directions, island[:2], island[2:])
    guarded_inner, _ = box_distances(camera, directions, island[:2]-island_margin_m, island[2:]+island_margin_m)
    _, outer = box_distances(camera, directions, np.zeros(2), np.full(2, field_size))
    blocked = np.minimum(guarded_inner, outer) < ranges+.015
    near_slot = abs(offsets) <= search+.052
    middle_column = len(offsets)//2
    if blocked[middle_column] and trace is None:
        geometry_blocks = min(inner[middle_column], outer[middle_column]) < ranges[middle_column]+.015
        return dict(status="wall_blocks_slot" if geometry_blocks else "near_island_corner")
    cropped = quick_reject and sampler is not None and trace is None
    mat_reference = None
    if cropped:
        base_pixels = projected_columns(horizontal, HEIGHTS[BASE], lens)
        base_rgb, base_valid = sampler(base_pixels, lens["image_support"])
        window = base_window(base_rgb, base_valid & ~blocked[None, :], near_slot, offsets, search, legacy_green)
        if window is None:
            return dict(status="no_floor_contrast")
        tested, mat_reference = window
        pixels, sampled, valid = sample_candidate_window(horizontal, tested, lens, sampler, base_pixels, base_rgb, base_valid)
        offsets, blocked, ranges = offsets[tested], blocked[tested], ranges[tested]
        inner, outer = inner[tested], outer[tested]
    else:
        pixels = projected_columns(horizontal, HEIGHTS, lens)
        if trace is not None:
            trace.update(floor=[], blocked=pixels[FLOOR_ROW, near_slot & blocked][::3].round(2).tolist())
        if blocked[middle_column]:
            geometry_blocks = min(inner[middle_column], outer[middle_column]) < ranges[middle_column]+.015
            return dict(status="wall_blocks_slot" if geometry_blocks else "near_island_corner")
        sampled, valid = sampler(pixels, lens["image_support"]) if sampler else sample_rgb(image, pixels, lens["image_support"])
    valid &= ~blocked[None, :]
    colours = colour_scores(sampled)
    brightness, mat = mat_levels(sampled, valid)
    green, green_opponent = (None, None) if legacy_green else green_sign_strength(sampled)
    dark_floor = None
    balanced = balanced_opponent = white = None
    if green is not None and not cropped:
        floor_area = np.ix_(BASE, near_slot)
        floor_values = sampled[floor_area][mat[floor_area]]
        if len(floor_values) >= 12:
            floor_brightness = brightness[floor_area][mat[floor_area]]
            mat_reference = np.median(floor_brightness), floor_values
    if mat_reference is not None:
        floor_brightness, floor_values = mat_reference
        dark_floor = ((brightness[BASE] < .70*floor_brightness) & valid[BASE]).mean(axis=0) >= .66
        if local_white:
            white = floor_values
    if trace is not None:
        floor_rows = np.flatnonzero(MAT)[::2]
        floor_columns = np.flatnonzero(near_slot)[::3]
        region = np.ix_(floor_rows, floor_columns)
        trace["floor"] = pixels[region][valid[region]].round(2).tolist()
    candidates = []
    for channel, colour in enumerate(("red", "green")):
        green_footprint = channel == 1 and green is not None
        threshold = .13 if channel == 0 else .085
        if green_footprint:
            if dark_floor is None:
                continue
            core = dark_floor
        else:
            core = ((colours[BASE, :, channel] >= threshold) & valid[BASE]).mean(axis=0) >= .66
        for first, last in eligible_base_runs(core, offsets, search):
            middle = (offsets[first]+offsets[last-1])*.5
            width = (last-first)*LATERAL_STEP_M
            left, right = slice(first-6, first-2), slice(last+2, last+6)
            if min(mat[MAT, left].mean(), mat[MAT, right].mean()) < .55:
                continue
            width_px = np.linalg.norm(pixels[FLOOR_ROW, last-1]-pixels[FLOOR_ROW, first])
            if width_px < 4:
                continue
            inset = max(1, (last-first)//6)
            columns = slice(first+inset, last-inset)
            using_white = False
            if green_footprint:
                strength = green[GREEN_FACE, columns]
                matches = (strength >= GREEN_MIN) & valid[GREEN_FACE, columns]
                if matches.mean() < .60 or np.mean(matches.mean(axis=0) >= .57) < .65:
                    if white is None:
                        continue
                    if balanced is None:
                        reference = np.median(white, axis=0)
                        gains = np.clip(reference.mean()/np.maximum(reference, 1), .75, 1.35)
                        balanced, balanced_opponent = green_sign_strength(sampled*gains)
                        # Require a raw green excess before local white balance can rescue a patch.
                        r, g, _ = np.moveaxis(sampled.astype(float), -1, 0)
                        balanced = np.where((g-r >= 1) & (green_opponent >= .024), balanced, 0.)
                    matches = (balanced[GREEN_FACE, columns] >= .12) & valid[GREEN_FACE, columns]
                    if matches.mean() < .62 or np.mean(matches.mean(axis=0) >= .57) < .65:
                        continue
                    context, dark = nearby_dark_samples(brightness, colours, valid, left, right)
                    if dark.sum() < 8 or np.median(balanced[GREEN_FACE, columns]) < np.quantile(balanced[context][dark], .8)+.05:
                        continue
                    using_white = True
                mat_luma = min(np.median(brightness[MAT, left]), np.median(brightness[MAT, right]))
                face_luma = np.median(brightness[BASE, columns])
                contrast = float((mat_luma-face_luma)/max(1., mat_luma))
                if contrast < .23:
                    continue
            else:
                flank_chroma = max(float(np.median(colours[MAT, left, channel])), float(np.median(colours[MAT, right, channel])))
                contrast = float(np.median(colours[BASE, first:last, channel])) - max(0., flank_chroma)
                if contrast < threshold:
                    continue
            candidates.append((colour, channel, first, last, middle, width, width_px, contrast, left, right, columns, using_white))
    if len(candidates) != 1:
        return dict(status="multiple_floor_candidates" if candidates else "no_floor_contrast")

    colour, channel, first, last, middle, width, width_px, contrast, left, right, columns, using_white = candidates[0]
    if colour_only:
        return dict(colour=colour, offset_mm=float(round(middle*1000, 1)), status="floor_candidate")
    uses_opponent = channel == 1 and green is not None
    hue = balanced if using_white else green if uses_opponent else colours[:, :, channel]
    minimum = .12 if using_white else GREEN_MIN if uses_opponent else .065
    top_guard_rows = 6 if lens["image_support"].get("inner_cap") else 3
    face = grow_face(hue, valid, mat, columns, pixels, minimum=minimum, top_guard_rows=top_guard_rows)
    face_rows = face.pop("face_rows", None)
    separated_rows = face.pop("separated_rows", None)
    colour_evidence = None
    if uses_opponent:
        tested = np.ix_(GREEN_FACE, np.arange(columns.start, columns.stop))
        green_pixels = (hue[tested] >= minimum) & valid[tested]
        # Use neighboring dark pixels as a separate check on green-vs-black.
        context, dark = nearby_dark_samples(brightness, colours, valid, left, right)
        opponent = balanced_opponent if using_white else green_opponent
        colour_evidence = dict(green_pct=round(100*float(green_pixels.mean())), local_white=using_white,
                               face_opponent=round(float(np.median(opponent[tested])), 3),
                               dark_opponent=round(float(np.median(opponent[context][dark])), 3) if dark.any() else None,
                               dark_green_pct=round(100*float((hue[context][dark] >= minimum).mean())) if dark.any() else None)
        if trace is not None:
            trace["green_support"] = pixels[tested][green_pixels][::3].round(2).tolist()
            trace["dark_reference"] = pixels[context][dark][::2].round(2).tolist()

    # The wall intercept separates rays that reach the floor, strike the wall,
    # or pass above it into the background.
    backdrop_distance = np.minimum(inner, outer)
    camera_height = lens["fixed_height_m"]
    wall_height = camera_height+(HEIGHTS[:, None]-camera_height)*(backdrop_distance[columns]/ranges[columns])
    wall = (wall_height >= 0) & (wall_height <= BARRIER_HEIGHT_M) & valid[:, columns]
    if "top_mm" in face or separated_rows:
        face["edge_range_m"] = round(float(np.median(ranges[columns])), 4)
        face["background_range_m"] = round(float(np.median(backdrop_distance[columns])), 4)
    if separated_rows:
        end, reappears = separated_rows
        gap_rows = slice(end, reappears)
        shown = valid[gap_rows, columns]
        background = wall[gap_rows]
        # A measured strip across the face between the first edge and a
        # second same-coloured patch can separate the two patches.
        dark = (brightness[gap_rows, columns] < 85) & (colours[gap_rows, columns].max(axis=-1) < .10)
        white = mat[gap_rows, columns]
        gap = shown & ((background & dark) | white)
        face["gap_background_pct"] = round(100*float(gap.mean())) if gap.size else 0
        if trace is not None:
            trace["separated_top"] = projected_line(pixels, columns,
                                                    np.full(columns.stop-columns.start, face["separated_edge_mm"]/1000))
            trace["colour_returns"] = projected_line(pixels, columns, np.full(columns.stop-columns.start, HEIGHTS[reappears]))
    dark_gap = None
    if "top_mm" in face:
        gap = (HEIGHTS >= face["top_mm"]/1000+.010) & (HEIGHTS <= .100)
        wall_gap = wall[gap]
        dark = (brightness[gap, columns] < 85) & (colours[gap, columns].max(axis=-1) < .10)
        if wall_gap.any():
            dark_gap = round(100*float(dark[wall_gap].mean()))
    if trace is not None:
        edges = pixels[FLOOR_ROW, [[first-1, first], [last-1, last]]].mean(axis=1)
        trace["width"] = edges.round(2).tolist()
        trace["mat"] = np.concatenate((pixels[MAT, left], pixels[MAT, right]), axis=1).reshape(-1, 2).round(2).tolist()
        count = columns.stop-columns.start
        if face_rows:
            start, end = face_rows
            trace["face"] = pixels[start:end:2, columns][:, ::3].reshape(-1, 2).round(2).tolist()
            trace["top"] = projected_line(pixels, columns, np.full(count, face["top_mm"]/1000))
            if "base_mm" in face:
                trace["base"] = projected_line(pixels, columns, np.full(count, face["base_mm"]/1000))
        top_at_slot = camera_height + (BARRIER_HEIGHT_M-camera_height)*ranges[columns]/backdrop_distance[columns]
        trace["wall_top"] = projected_line(pixels, columns, top_at_slot)
    return dict(status="floor_candidate", colour=colour, width_mm=float(round(width*1000, 1)), width_px=round(float(width_px), 1),
                offset_mm=float(round(middle*1000, 1)), offset_deg=round(math.degrees(math.atan2(middle, face_range)), 2),
                floor_contrast=round(contrast, 3), dark_wall_gap_pct=dark_gap, colour_evidence=colour_evidence, **face)
