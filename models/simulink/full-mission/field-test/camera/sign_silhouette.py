"""Controlled rendering of a sign against an archived camera background."""

from itertools import product
import json

import cv2
import numpy as np

from optics import project
from sign_height_observation import estimate


def render_sign(background, calibration, xy, height, yaw, colour, light=1.0, sigma=.65,
                profile=None, width=.05, depth=.05):
    corners = np.asarray(list(product((-width/2, width/2), (-depth/2, depth/2))))
    c, s = np.cos(yaw), np.sin(yaw)
    corners = corners @ np.array([[c, s], [-s, c]]) + xy
    points = np.column_stack((np.tile(corners, (2, 1)),
                             np.repeat([0, height], 4) - calibration['fixed_height_m']))
    pixels = project(points, calibration['parameters'], calibration['model'])
    pad = int(np.ceil(5 * sigma)) + 3
    start = np.maximum(0, np.floor(pixels.min(axis=0)).astype(int) - pad)
    end = np.minimum(background.shape[1::-1], np.ceil(pixels.max(axis=0)).astype(int) + pad + 1)
    if np.any(end <= start):
        return background
    polygon = cv2.convexHull(np.rint((pixels - start) * 16).astype(np.int32))
    mask = np.zeros(tuple((end - start)[::-1]), np.uint8)
    cv2.fillConvexPoly(mask, polygon, 255, lineType=cv2.LINE_AA, shift=4)
    alpha = cv2.GaussianBlur(mask, (0, 0), sigma).astype(np.float32)[..., None] / 255
    nominal = np.array({'red': [200, 45, 58], 'green': [49, 168, 61], 'neutral': [151, 150, 154]}[colour])
    if profile is None:
        tint = nominal * light
    else:
        x = np.arange(start[0], end[0])
        fraction = (x-pixels[:, 0].min()) / max(1., np.ptp(pixels[:, 0]))
        tint = profile.colour(nominal, fraction, light)
    frame = background.copy()
    patch = frame[start[1]:end[1], start[0]:end[0]]
    patch[...] = np.rint(patch * (1 - alpha) + tint * alpha).astype(np.uint8)
    return frame


class SignImageSource:
    def __init__(self, root, config):
        self.calibration = json.loads((root / config['calibration']).read_bytes())
        raw = np.frombuffer((root / config['background']).read_bytes(), np.uint8)
        self.background = cv2.cvtColor(cv2.imdecode(raw, cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
        self.camera_forward = config['cameraForwardM']
        self.config = config
        cv2.setNumThreads(1)

    def ground_coordinates(self, dx, dy, heading):
        c, s = np.cos(heading), np.sin(heading)
        return np.array([c * dx + s * dy - self.camera_forward, -s * dx + c * dy])

    def sample(self, physical, observed, height, colour):
        xy = self.ground_coordinates(*physical)
        distance = float(np.linalg.norm(xy))
        if distance < .18 or distance > 1.25:
            return {'status': 'range_outside_experiment', 'cameraRangeM': distance}
        rgb = self.background
        if self.config.get('renderSign', True):
            rgb = render_sign(rgb, self.calibration, xy, height, -physical[2], colour.lower(),
                              self.config['relativeBrightness'], self.config['blurPixels'])
        hint = self.ground_coordinates(*observed) + self.config['hintOffsetXYm']
        answer = estimate(rgb, self.calibration, hint, -observed[2])
        return dict(cameraRangeM=distance, **answer)
