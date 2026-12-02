"""Identify the legal start straight in a frame normalized to the bottom wall."""

import math

import numpy as np

from .open_start_probes import START_SWEEPS, chord_angle, encoded_open_direction


_IMPOSSIBLE_NARROW_POSE = object()
_NARROW_START_MIN_AXLE_M = .22


def _lines(points, axis):
    """Extract persistent axis-aligned segments from projected returns."""
    values = points[:, axis]
    origin = -3.6
    counts, edges = np.histogram(values, bins=360, range=(origin, -origin))
    strong = np.flatnonzero(counts >= 5)
    lines = []
    for index in sorted(strong, key=lambda i: counts[i], reverse=True)[:20]:
        center = (edges[index] + edges[index + 1]) * 0.5
        if any(abs(center - value) < 0.04 for value, _, _ in lines):
            continue
        on_line = abs(values - center) <= 0.023
        tangential = points[on_line, 1 - axis]
        lo, hi = np.quantile(tangential, (0.01, 0.99))
        lines.append((float(np.median(values[on_line])), float(lo), float(hi)))
    return lines


def _hypotheses(points, heading_error, args, bay_left, bay_right):
    c, s = math.cos(heading_error), math.sin(heading_error)
    x, y = points.T
    aligned = np.column_stack((c * x - s * y, s * x + c * y))
    cross = _lines(aligned, 0)
    side = _lines(aligned, 1)
    candidates = []
    for wall, yl, yh in side:
        distance = abs(wall)
        if not 0.06 <= distance <= 1.03:
            continue
        sign = -1 if wall > 0 else 1
        inward = sign * (aligned[:, 1] - wall)
        if np.count_nonzero(inward < -0.04) > len(points) * 0.015:
            continue
        direction = "COUNTER" if sign == 1 else "CLOCK"
        # In the normalized field the nearest outer line is the bottom wall.
        heading = heading_error + (0.0 if sign == 1 else math.pi)
        py = -1.5 + distance - args.lidar_offset_x * math.sin(heading) - args.lidar_offset_y * math.cos(heading)
        offset_x = args.lidar_offset_x * math.cos(heading) - args.lidar_offset_y * math.sin(heading)
        for first, low, high in cross:
            if abs(first) < 0.025 or high - low < 0.06:
                continue
            for second, bottom, top in cross:
                if first >= second or top - bottom < 0.06:
                    continue
                gap = second - first
                if distance <= args.parking_wall_length_m + 0.04 and first < 0 < second:
                    if abs(gap - (bay_right - bay_left)) < 0.045 and yh - yl <= 0.65:
                        bay_depths = (inward >= -0.015) & (inward <= args.parking_wall_length_m + 0.025)
                        faces = [inward[bay_depths & (abs(aligned[:, 0] - edge) < 0.017)] for edge in (first, second)]
                        if all(len(face) >= 5 and np.ptp(face) > 0.06 for face in faces):
                            x_sensor = (bay_left + bay_right - sign * (first + second)) / 2
                            candidates.append((3.5 - 4 * abs(gap - bay_right + bay_left),
                                               x_sensor-offset_x, py, heading, direction, "obstacle", True))
                if (first < 0 < second and abs(gap - 3.0) < 0.095 and yh - yl >= 1.8
                        and high - low >= 0.14 and top - bottom >= 0.14):
                    if max(abs(yl - first), abs(yh - second)) > 0.64:
                        continue
                    x_sensor = -sign * (first + second) / 2
                    px = x_sensor - offset_x
                    if abs(px) > 0.51:
                        continue
                    xs = x_sensor + sign * aligned[:, 0]
                    if getattr(args, "free_race_lookahead_layout", False):
                        # Two end-wall fragments can make a wide histogram
                        # band at the wrong side-wall distance. The outer
                        # wall must also be present between those fragments.
                        central = (abs(xs) < .85) & (abs(inward) <= .014)
                        if np.count_nonzero(central) < 12 or np.ptp(xs[central]) < .25:
                            continue
                    bay_band = (inward > 0.045) & (inward < args.parking_wall_length_m + 0.025)
                    edges = [inward[bay_band & (abs(xs - edge) < 0.023)] for edge in (bay_left, bay_right)]
                    both = all(len(samples) >= 5 and np.ptp(samples) >= 0.065 for samples in edges)
                    candidates.append((yh-yl-4*abs(gap-3.0), px, py, heading, direction,
                                       "obstacle" if both else "free", False))
    return candidates


def _three_wall_fallback(points, angle, args):
    """Fit a continuous outer wall and opposing end walls despite grazing outliers."""
    candidates = []
    # The chord peak may describe a small part of a single shallow wall.
    for yaw in (angle, angle-.8, angle+.8, angle-1.6, angle+1.6):
        theta = math.radians(yaw)
        c, s = math.cos(theta), math.sin(theta)
        u, v = (points @ np.array([[c, s], [-s, c]])).T
        end = _lines(np.column_stack((u, v)), 0)
        for left, left_lo, left_hi in end:
            for right, right_lo, right_hi in end:
                if (not left < 0 < right or abs(right-left-3.) > .06
                        or min(left_hi-left_lo, right_hi-right_lo) < .20):
                    continue
                middle = (left+right)/2.
                central = np.abs(u-middle) <= .72
                if not np.any(central):
                    continue
                side = _lines(np.column_stack((u[central], v[central])), 1)
                for sign in (-1, 1):
                    # Test a positive outer-wall witness in each direction.
                    # A candidate on the island would leave many returns on
                    # its outside, including the real continuous outer wall.
                    for wall, lo, hi in side:
                        inward = (v-wall)*sign
                        outside = inward < -.060
                        if (not .07 <= -sign*wall <= 1.03 or hi-lo < .55
                                or np.count_nonzero(outside) > len(v)*.045):
                            continue
                        same = np.abs(v-wall) <= .022
                        near = central & same
                        if near.sum() < 36:
                            continue
                        full_wall = (np.ptp(u[same]) >= 1.8 and np.any(same & (u < middle-.55))
                                     and np.any(same & (u > middle+.55)))
                        if not full_wall and not _short_outer_box_wall(u[same], u, inward, middle, -sign*wall):
                            continue
                        heading = theta + (math.pi if sign < 0 else 0.)
                        ch, sh = math.cos(heading), math.sin(heading)
                        rear_x = -sign*middle-args.lidar_offset_x*ch+args.lidar_offset_y*sh
                        rear_y = -1.5 - sign*wall - args.lidar_offset_x*sh - args.lidar_offset_y*ch
                        if abs(rear_x) > .51:
                            continue
                        score = near.sum() - 2*outside.sum() - 6*abs(yaw-angle)
                        if not full_wall:
                            # Prefer the original, longer witness whenever it qualifies.
                            score -= len(points)
                        candidates.append((score, rear_x, rear_y, heading,
                                           'CLOCK' if sign < 0 else 'COUNTER', 'free', False))
    return candidates


def _short_outer_box_wall(side, u, inward, middle, distance):
    """Corroborate a short outer wall with the measured 1 m starting gap."""
    if not .22 <= distance <= .37 or np.ptp(side) < 1.10:
        return False
    # Grazing returns disappear at each end. Check continuity around the
    # scanner's perpendicular sightline instead of the field's midpoint.
    if not all(np.count_nonzero((side >= lo) & (side < lo+.10)) >= 4
               for lo in np.arange(-.4, .35, .10)):
        return False
    # Every layout has an island face across the middle metre. A positive
    # parallel face one metre inward makes the short wall an outer wall.
    across = u[(np.abs(u-middle) <= .42) & (np.abs(inward-1.) <= .038)]
    return len(across) >= 36 and np.ptp(across) >= .24


def classify_start(scans, args, bay_left, bay_right, *, direction_constraint=None):
    """Fit the outer wall, end walls and optional bay while the robot is still."""
    scans = [np.asarray(scan, dtype=float) for scan in scans if len(scan) > 6]
    if not scans:
        return None
    points = np.concatenate(scans)
    points = points[np.isfinite(points).all(axis=1)]
    if len(points) < 40:
        return None
    # Estimate the field axes from chords inside each ordered sweep. The
    # modulo 90° removes the distinction between end and side walls.
    angle = chord_angle(scans)
    if angle is None:
        return None
    candidates = _hypotheses(points, math.radians(angle), args, bay_left, bay_right)
    lookahead_layout = getattr(args, "free_race_lookahead_layout", False)
    for fallback in (False, True) if lookahead_layout else (False,):
        if fallback:
            candidates = _three_wall_fallback(points, angle, args)
        for _, x, y, heading, direction, mode, in_bay in sorted(candidates, key=lambda item: item[0], reverse=True):
            if direction_constraint is not None and direction != direction_constraint:
                continue
            result = dict(x=x, y=y, h=math.degrees(heading), direction=direction, mode=mode, in_bay=in_bay)
            if lookahead_layout and not in_bay:
                mode_proof = _verify_mode(scans, x, y, heading, args, (bay_left, bay_right))
                if mode_proof is _IMPOSSIBLE_NARROW_POSE:
                    continue
                if mode_proof is None:
                    return None
                result["mode"], result["mode_proof"] = mode_proof
            return result
    return None


def classify_stable_start(scans, args, bay_left, bay_right, *, direction_constraint=None):
    """Compare adjacent short windows, including the newest stationary sweep."""
    if len(scans) < 5:
        return None
    first = classify_start(scans[-5:-1], args, bay_left, bay_right, direction_constraint=direction_constraint)
    newest = classify_start(scans[-4:], args, bay_left, bay_right, direction_constraint=direction_constraint)
    if not first or not newest:
        return None
    if any(first[key] != newest[key] for key in ("mode", "direction", "in_bay")):
        return None
    yaw_delta = (newest["h"]-first["h"]+180.) % 360. - 180.
    if math.hypot(newest["x"]-first["x"], newest["y"]-first["y"]) > .045 or abs(yaw_delta) > 3.:
        return None
    return newest


def _single_divider_bay(scans, args, bay_left, bay_right):
    """Recover a bay start from one visible divider and the nearby outer wall."""
    angle = chord_angle(scans[:4])
    if angle is None:
        return None
    yaw = math.radians(angle)
    c, s = math.cos(yaw), math.sin(yaw)
    correction = np.array([[c, s], [-s, c]])
    aligned = [scan @ correction for scan in scans]
    points = np.concatenate(aligned)
    candidates = []
    for wall, lo, hi in _lines(points, 1):
        if not .065 <= abs(wall) <= .18 or hi-lo < .13:
            continue
        sign = 1 if wall < 0 else -1
        if np.count_nonzero(sign*(points[:, 1]-wall) < -.025) > .015*len(points):
            continue
        heading = yaw + (math.pi if sign < 0 else 0.)
        cs, sn = math.cos(heading), math.sin(heading)
        dx = args.lidar_offset_x*cs-args.lidar_offset_y*sn
        dy = args.lidar_offset_x*sn+args.lidar_offset_y*cs
        for plane, _, _ in _lines(points, 0):
            section = sign*plane
            if not .065 <= abs(section) <= .28:
                continue
            edge = bay_left if section < 0 else bay_right
            x = edge-section-dx
            body_x = (x-cs*args.robot_rear_overhang_m, x+cs*(args.robot_length_m-args.robot_rear_overhang_m))
            half_width_projection = abs(sn)*args.robot_width_m*.5
            if (min(body_x)-half_width_projection < bay_left-.012
                    or max(body_x)+half_width_projection > bay_right+.012):
                continue
            votes = 0
            for scan in aligned:
                inset = sign*(scan[:, 1]-wall)
                on_face = (abs(scan[:, 0]-plane) <= .017) & (.025 <= inset) & (inset <= args.parking_wall_length_m+.02)
                face = inset[on_face]
                if len(face) >= 5 and np.ptp(face) >= .075:
                    votes += 1
            if votes >= 7:
                candidates.append(dict(x=x, y=-1.5+abs(wall)-dy, h=math.degrees(heading),
                                       direction='COUNTER' if sign > 0 else 'CLOCK', mode='obstacle', in_bay=True,
                                       mode_proof='single_divider_and_outer_wall', divider_votes=votes))
    return candidates[0] if len(candidates) == 1 else None


def classify_encoded_start(scans, args, bay_left, bay_right, *, diagnostics=None):
    """Keep the bay proof and make the Open end-wall probes authoritative on direction."""
    legacy = classify_stable_start(scans, args, bay_left, bay_right)
    if legacy is not None and legacy["in_bay"]:
        return legacy
    if len(scans) < START_SWEEPS:
        if diagnostics is not None:
            diagnostics['reason'] = 'collecting_stationary_start_sweeps'
        return None
    # A close outer wall plus an upright divider is direct bay evidence.
    # The long wall distances, when visible around that divider, can also
    # happen to fit an Open band in the opposite direction.
    bay = _single_divider_bay(scans, args, bay_left, bay_right)
    if bay is not None:
        return bay
    probe = encoded_open_direction(scans, args, diagnostics)
    if probe is None:
        return legacy if legacy is not None and legacy['mode'] == 'obstacle' else None
    narrow = "narrow_sides_m" in probe
    if legacy is not None and legacy["mode"] == "obstacle" and not narrow:
        return legacy

    direction = probe["direction"]
    result = legacy if legacy is not None and legacy["direction"] == direction else classify_stable_start(
        scans, args, bay_left, bay_right, direction_constraint=direction)
    if result is None:
        if diagnostics is not None:
            diagnostics.update(reason='start_wall_fit_or_mode_unqualified', direction_proof=probe)
        return None
    if result["mode"] == "obstacle" and not narrow:
        return result
    theta = math.radians(result["h"])
    sensor_x = result["x"]+1.5+args.lidar_offset_x*math.cos(theta)-args.lidar_offset_y*math.sin(theta)
    front = sensor_x if direction == "CLOCK" else 3.-sensor_x
    if abs(probe["front_m"]-front) > .06 or abs(probe["rear_m"]-(3.-front)) > .06:
        if diagnostics is not None:
            diagnostics.update(reason='start_wall_fit_disagrees_with_end_probes', direction_proof=probe)
        return None
    if narrow and result["mode"] == "obstacle":
        # A repeatable 600 mm corridor rules out a full-width Obstacle start.
        # Check that the selected map pose actually uses the probed outer side.
        side = probe["narrow_sides_m"][0 if direction == "CLOCK" else 1]
        sensor_y = result["y"]+1.5+args.lidar_offset_x*math.sin(theta)+args.lidar_offset_y*math.cos(theta)
        if abs(sensor_y-side) > .045:
            if diagnostics is not None:
                diagnostics.update(reason='start_wall_fit_disagrees_with_side_probes', direction_proof=probe)
            return None
        result = {**result, "mode": "free", "mode_proof": "repeated_narrow_side_probes"}
    return {**result, "direction": direction, "direction_proof": probe}


def refine_parked_start(scans, args, bay_left, bay_right, result):
    """Measure the rear axle from the bay faces after positive bay classification."""
    heading = math.radians(result["h"])
    depth = args.parking_wall_length_m
    c, s = math.cos(heading), math.sin(heading)
    rotation = np.array([[c, s], [-s, c]])
    sensor = np.array([result["x"], result["y"]]) + np.array(
        [args.lidar_offset_x, args.lidar_offset_y]) @ rotation
    remaining = scans[-5:]
    votes = [[], [], []]
    for scan in remaining:
        x, y = (np.asarray(scan) @ rotation + sensor).T
        outer = (bay_left - .04 < x) & (x < bay_right + .04) & (abs(y + 1.5) <= .021)
        if outer.sum() >= 12 and np.ptp(x[outer]) >= .10:
            votes[0].append(-1.5 - float(np.median(y[outer])))
        inset = (-1.48 < y) & (y <= -1.5 + depth - .008)
        for i, face in enumerate((bay_left, bay_right), 1):
            on_face = inset & (abs(x - face) <= .020)
            if on_face.sum() >= 8 and np.ptp(y[on_face]) >= .055:
                votes[i].append(face - float(np.median(x[on_face])))
    corrections = [
        float(np.median(values)) if len(values) >= 3 and np.ptp(values) <= .012 else None
        for values in votes
    ]
    dy, left, right = corrections
    if dy is None or (left is None and right is None):
        return result  # Retain the independently measured startup seed.
    if left is not None and right is not None and abs(left-right) > .018:
        return result  # The observed divider spacing disagrees with the configured gap.
    # The right-hand divider is fixed at the gate. The movable divider checks
    # that result and supplies the along-bay correction when the fixed face is hidden.
    dx = right if right is not None else left
    return dict(result, x=result["x"]+dx, y=result["y"]+dy,
                bay_refinement=dict(outer_votes=len(votes[0]), left_votes=len(votes[1]),
                                    right_votes=len(votes[2]), fixed_divider_used=right is not None,
                                    correction_m=[dx, dy]))


def _verify_mode(scans, x, y, heading, args, divider_edges):
    """Use repeated measured sightlines to distinguish an empty divider region."""
    c, s = math.cos(heading), math.sin(heading)
    sensor_x = x + c*args.lidar_offset_x - s*args.lidar_offset_y
    sensor_y = y + 1.5 + s*args.lidar_offset_x + c*args.lidar_offset_y
    present = np.zeros(2, dtype=int)
    clear = np.zeros(2, dtype=int)
    narrow = 0
    for scan in scans:
        local_x, local_y = scan.T
        px = sensor_x + c*local_x - s*local_y
        py = sensor_y + s*local_x + c*local_y
        for plane in (.50, .55, .60, .65, .70):
            core = (abs(px) <= .46) & (abs(py-plane) <= .029) & (py > sensor_y+.04)
            if np.count_nonzero(core) >= 7 and np.ptp(px[core]) >= .20:
                narrow += 1
                break
        for index, edge in enumerate(divider_edges):
            returns = (abs(px-edge) <= .035) & (py >= .085) & (py <= args.parking_wall_length_m+.025)
            if np.count_nonzero(returns) >= 3:
                present[index] += 1
            # A real outer-wall echo must pass through the divider strip with
            # depth to spare. Cover the uncertainty in the fitted edge too.
            outer = (abs(py) < .035) & (sensor_y > args.parking_wall_length_m+.05)
            xs, ys = px[outer], py[outer]
            slope = (xs-sensor_x)/(ys-sensor_y)
            lo = sensor_x + slope*(.055-sensor_y)
            hi = sensor_x + slope*(args.parking_wall_length_m-.035-sensor_y)
            low, high = np.minimum(lo, hi), np.maximum(lo, hi)
            bounds = np.linspace(edge-.025, edge+.025, 7)
            covers = all(np.count_nonzero((low <= a) & (high >= b)) >= 3
                         for a, b in zip(bounds[:-1], bounds[1:]))
            if covers:
                clear[index] += 1
    obstacle_zone = x >= -.045 and .38 < y+1.5 < .65
    if obstacle_zone and np.any(present >= 2):
        return "obstacle", "repeated_divider_returns"
    if narrow >= 2:
        # Swapping the outer and island walls puts the axle near 120 mm
        # and flips the direction. Keep a loose bound so legitimate starts
        # near the center of the 600 mm corridor still qualify.
        if not _NARROW_START_MIN_AXLE_M <= y+1.5 <= .63:
            return _IMPOSSIBLE_NARROW_POSE
        return "free", "repeated_narrow_inner_face"
    if not obstacle_zone:
        return "free", "outside_obstacle_start_zone"
    if np.any(clear >= 2):
        return "free", "repeated_returns_through_divider"
    return None
