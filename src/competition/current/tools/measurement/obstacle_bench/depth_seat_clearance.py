"""Use positive depth returns to test a 50 mm obstacle's occupied volume."""

import numpy as np

from analyze_obstacle_height import FX
from score_survey_frames import rotation
from survey_perception_models import LENS_HEIGHT, U


_OFFSETS = np.asarray([(x, y) for x in (-.024, -.012, 0., .012, .024)
                       for y in (-.024, -.012, 0., .012, .024)])
FLOOR_PLACEMENT_MASK = (1 << len(_OFFSETS)) - 1


def seat_floor_mask(frame, goal):
    """Find measured floor inside the inset footprint of each plausible placement."""
    relative = (goal - frame.origin) @ rotation(-frame.heading)
    if not .25 <= relative[0] <= 1.47:
        return 0
    points = getattr(frame, 'seat_floor_points', None)
    if points is None:
        rows, columns = np.nonzero(frame.valid & (abs(frame.height) <= .007))
        forward = frame.axial[rows, columns]
        points = np.column_stack((forward, forward*U[rows, columns]))
        frame.seat_floor_points = points
    nearby = points[(abs(points-relative) <= .080).all(axis=1)]
    if not len(nearby):
        return 0
    world = nearby @ rotation(frame.heading) + frame.origin
    inside = (abs(world[:, None, :] - (goal + _OFFSETS)[None, :, :]) <= .019).all(axis=2)
    return sum(1 << int(index) for index in np.flatnonzero(inside.any(axis=0)))


def _slab(delta, rays, low, high):
    parallel = abs(rays) < 1e-8
    with np.errstate(divide='ignore', invalid='ignore'):
        start = (delta + low)/rays
        end = (delta + high)/rays
    inside = (delta + low <= 0.) & (delta + high >= 0.)
    return (np.where(parallel, np.where(inside, -np.inf, np.inf), np.minimum(start, end)),
            np.where(parallel, np.where(inside, np.inf, -np.inf), np.maximum(start, end)))


def seat_volume_mask(frame, goal):
    """Include measured rays through the inset sign, with a farther valid return."""
    floor = seat_floor_mask(frame, goal)
    if floor == FLOOR_PLACEMENT_MASK:
        return floor
    forward, lateral = (goal-frame.origin) @ rotation(-frame.heading)
    if not .25 <= forward <= 1.47:
        return floor
    columns = 49.5 - FX*(lateral+np.asarray([-.08,-.08,.08,.08]))/(forward+np.asarray([-.08,.08,-.08,.08]))
    first = max(0, int(np.floor(columns.min())))
    last = min(100, 1+int(np.ceil(columns.max())))
    if first >= last:
        return floor
    vertical = frame.vertical[:, first:last]
    lower = LENS_HEIGHT + vertical*(forward-.085)
    upper = LENS_HEIGHT + vertical*(forward+.085)
    touches_height = (np.minimum(lower, upper) <= .041) & (np.maximum(lower, upper) >= .011)
    rows = np.flatnonzero((touches_height & frame.valid[:, first:last]).any(axis=1))
    if not len(rows):
        return floor
    rays = getattr(frame, 'seat_world_rays', None)
    if rays is None:
        rays = np.column_stack((np.ones(100), U[0])) @ rotation(frame.heading)
        frame.seat_world_rays = rays
    world = rays[first:last]
    centers = goal + _OFFSETS - frame.origin
    in_x, out_x = _slab(centers[:, 0, None], world[None, :, 0], -.019, .019)
    in_y, out_y = _slab(centers[:, 1, None], world[None, :, 1], -.019, .019)
    in_z, out_z = _slab(-LENS_HEIGHT, vertical[rows], .011, .041)
    enter = np.maximum(np.maximum(in_x, in_y)[:, None, :], in_z[None, :, :])
    exit_xy = np.minimum(out_x, out_y)[:, None, :]
    exit_volume = np.minimum(exit_xy, out_z[None, :, :])
    through = (enter > 0) & (exit_volume >= enter+.010)
    beyond_sign = frame.axial[rows, first:last][None, :, :] >= exit_xy+.040
    count = np.count_nonzero(through & beyond_sign & frame.valid[rows, first:last][None, :, :], axis=(1, 2))
    return floor | sum(1 << int(index) for index in np.flatnonzero(count >= 2))


def seat_depth_evidence(frame, goal, *, corroboration=False):
    """Return through counts and optionally support for an RGB background vote."""
    relative = (goal + _OFFSETS - frame.origin) @ rotation(-frame.heading)
    forward, lateral = relative.T
    if np.min(forward) < .20 or np.max(forward) > 1.50:
        return (0, 0, False, False) if corroboration else (0, 0)
    columns = 49.5 - FX*lateral/forward
    spread = .014*FX/forward
    first = max(0, int(np.floor(np.min(columns-spread))))
    last = min(100, 1+int(np.ceil(np.max(columns+spread))))
    if first >= last:
        return (0, 0, False, False) if corroboration else (0, 0)
    window = np.s_[:, first:last]
    cross = U[0, first:last] * forward[:, None]
    across_seat = abs(cross - lateral[:, None]) <= .014
    height_at_seat = LENS_HEIGHT + frame.vertical[window] * forward[:, None, None]
    travel = frame.axial[window] - forward[:, None, None]
    through_air = (travel >= .055) & (height_at_seat >= .008) & (height_at_seat <= .040)
    # In a corner the low camera may see open floor beyond the seat while
    # its higher rays leave the mat and produce no return. A measured floor
    # endpoint behind the square is also a positive through-ray.
    through_to_floor = ((travel >= .030) & (height_at_seat >= .002) & (height_at_seat <= .032)
                        & (abs(frame.height[window]) <= .007))
    through = across_seat[:, None, :] & frame.valid[window] & (through_air | through_to_floor)
    # Treat a compact return near the seat as possible occupancy even if
    # multipath or edge pixels also report the more distant background.
    center_forward, center_lateral = relative[len(relative)//2]
    points = frame.sparse_forward, frame.sparse_lateral
    near = ((abs(points[0] - center_forward) <= .088) &
            (abs(points[1] - center_lateral) <= .074))
    heights = frame.height[frame.rows[near], frame.columns[near]]
    foreground = np.count_nonzero((heights >= .012) & (heights <= .115))
    counts = np.count_nonzero(through, axis=(1, 2))
    result = int(counts.min()), int(foreground)
    if not corroboration:
        return result
    raised = frame.raised_position_support(center_forward, center_lateral)
    partial = not raised and np.count_nonzero(counts) >= 7 and np.count_nonzero(counts >= 2) >= 2
    return (*result, bool(partial), raised)
