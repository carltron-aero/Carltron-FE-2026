"""Identify the legal start straight in a frame normalized to the bottom wall."""

import math

import numpy as np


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
                    bay_band = (inward > 0.045) & (inward < args.parking_wall_length_m + 0.025)
                    edges = [inward[bay_band & (abs(xs - edge) < 0.023)] for edge in (bay_left, bay_right)]
                    both = all(len(samples) >= 5 and np.ptp(samples) >= 0.065 for samples in edges)
                    candidates.append((yh-yl-4*abs(gap-3.0), px, py, heading, direction,
                                       "obstacle" if both else "free", False))
    return candidates


def classify_start(scans, args, bay_left, bay_right):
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
    chords = np.concatenate([scan[6:] - scan[:-6] for scan in scans if len(scan) > 6])
    length = np.linalg.norm(chords, axis=1)
    chords = chords[(length >= 0.012) & (length <= 0.22)]
    if len(chords) < 12:
        return None
    angles = (-np.degrees(np.arctan2(chords[:, 1], chords[:, 0])) + 45) % 90 - 45
    bins, edges = np.histogram(angles, bins=90, range=(-45, 45))
    center = (edges[int(np.argmax(bins))] + edges[int(np.argmax(bins))+1]) * .5
    residuals = (angles - center + 45) % 90 - 45
    angle = center + np.median(residuals[abs(residuals) < 2])
    candidates = _hypotheses(points, math.radians(angle), args, bay_left, bay_right)
    if not candidates:
        return None
    _, x, y, heading, direction, mode, in_bay = max(candidates, key=lambda item: item[0])
    return dict(x=x, y=y, h=math.degrees(heading), direction=direction, mode=mode, in_bay=in_bay)
