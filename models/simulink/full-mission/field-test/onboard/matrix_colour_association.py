"""Render a fixed background decoy and register a camera vote to a LiDAR cluster."""

from itertools import product

import cv2
import numpy as np

from .virtual_pillar_optics import project


def _yuv(rgb):
    image = np.tile(np.asarray(rgb, dtype=np.uint8), (2, 2, 1))
    return cv2.cvtColor(image, cv2.COLOR_RGB2YUV_I420).ravel()[[0, 4, 5]]


RED, GREEN = _yuv((200, 45, 58)), _yuv((49, 168, 61))


def _rotation(deg):
    angle = np.radians(deg)
    c, s = np.cos(angle), np.sin(angle)
    return np.array(((c, -s), (s, c)))


def _camera_pixels(field, heights, pose, lens, forward):
    xy = (np.asarray(field) - (pose.x, pose.y)) @ _rotation(pose.h)
    xy[:, 0] -= forward
    body = np.column_stack((xy, np.asarray(heights) - lens["fixed_height_m"]))
    return project(body, lens["parameters"], lens["model"])


def _paint(pose, ys, xs, samples, centre, size, height, tint, lens, forward):
    x, y = centre
    half = size / 2
    corners = np.array(list(product((x-half, x+half), (y-half, y+half), (0., height))))
    pixels = _camera_pixels(corners[:, :2], corners[:, 2], pose, lens, forward)
    if not np.all(np.isfinite(pixels)):
        return samples
    first = np.floor(pixels.min(axis=0)).astype(int) - 2
    last = np.ceil(pixels.max(axis=0)).astype(int) + 3
    if np.any(last-first > 1100):
        return samples
    xx, yy = xs-first[0], ys-first[1]
    candidates = np.flatnonzero((xx >= 0) & (xx < last[0]-first[0]) &
                                (yy >= 0) & (yy < last[1]-first[1]))
    if candidates.size == 0:
        return samples
    mask = np.zeros(tuple((last-first)[::-1]), np.uint8)
    hull = cv2.convexHull(np.rint((pixels-first)*16).astype(np.int32))
    cv2.fillConvexPoly(mask, hull, 255, shift=4)
    selected = candidates[mask[yy[candidates], xx[candidates]] != 0]
    if not selected.size:
        return samples
    painted = tuple(channel.copy() for channel in samples)
    for band, value in zip(painted, tint, strict=True):
        band[selected] = value
    return painted


def render(pose, ys, xs, samples, site, revealed, decoy, lens, forward):
    # Only the near target supplies LiDAR returns. The red silhouette is a
    # fixed camera-only distractor. Both reader variants see these same pixels.
    dx, dy, width, height = decoy
    result = _paint(pose, ys, xs, samples, (site.x+dx, site.y+dy), width, height, RED, lens, forward)
    if revealed:
        result = _paint(pose, ys, xs, result, (site.x, site.y), .05, .10, GREEN, lens, forward)
    return result


def lower_face_pixels(points, scan_pose, camera_pose, args, lens, forward):
    if scan_pose is None or camera_pose is None or len(points) < 4:
        return None
    body = points @ _rotation(args.lidar_offset_h).T + (args.lidar_offset_x, args.lidar_offset_y)
    # Sample the central returns across the observed face. Capture motion is
    # accounted for by reprojecting from the LiDAR time to the exposure pose.
    scope = np.argsort(np.arctan2(body[:, 1], body[:, 0]))
    chosen = scope[np.rint(np.linspace(.18, .82, 7) * (len(scope)-1)).astype(int)]
    face = body[chosen] @ _rotation(scan_pose.h).T + (scan_pose.x, scan_pose.y)
    height = np.repeat((.012, .023, .034), len(chosen))
    pixels = _camera_pixels(np.tile(face, (3, 1)), height, camera_pose, lens, forward)
    return pixels.reshape(3, 7, 2)


def registered_label(bgr):
    b, g, r = (p.astype(np.float32).reshape(3, 7) for p in bgr)
    light = np.maximum(65., np.maximum.reduce((r, g, b)))
    red = np.count_nonzero(np.count_nonzero(np.minimum(r-g, r-b)/light >= .15, axis=0) >= 2)
    green = np.count_nonzero(np.count_nonzero(np.minimum(g-r, g-b)/light >= .15, axis=0) >= 2)
    if red >= 4 and green <= 1:
        return "RED"
    if green >= 4 and red <= 1:
        return "GREEN"
    return "OTHER"
