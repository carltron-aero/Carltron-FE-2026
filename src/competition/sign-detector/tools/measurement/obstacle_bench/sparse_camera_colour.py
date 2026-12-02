"""Sample planar full-range YUV with the same order as RGB decode and remap."""

import os

import cv2
import numpy as np

from native_colour import planes_from_buffer
from sign_height_observation import rgb_sample_visibility


def visibility_parameters(support):
    ellipse = support['ellipse_diagnostic']
    angle = np.deg2rad(ellipse['angle_deg'])
    axes = np.asarray(ellipse['diameters_px'])/2 - support['uncertain_band_px']
    cap = support.get('inner_cap')
    cap_parameters = None
    if cap:
        radii = np.asarray(cap['radii_px'])
        margin = cap['margin_px']
        cap_parameters = (np.asarray(cap['centre_px']), radii.min()+margin, radii.max()+margin,
                          np.arange(len(radii)+1)*cap['step_deg'], np.r_[radii, radii[0]],
                          cap['first_angle_deg'], margin)
    return np.asarray(ellipse['centre_px']), np.cos(angle), np.sin(angle), axes, cap_parameters


def visible_native_samples(pixels, image_shape, parameters):
    centre, cosine, sine, axes, cap = parameters
    x, y = pixels[..., 0], pixels[..., 1]
    dx, dy = x-centre[0], y-centre[1]
    radius_sq = ((cosine*dx+sine*dy)/axes[0])**2 + ((-sine*dx+cosine*dy)/axes[1])**2
    valid = ((radius_sq < 1) & (x >= 1) & (y >= 1) & (x < image_shape[1]-2) & (y < image_shape[0]-2))
    if cap is None:
        return valid
    centre, lower, upper, angles, radii, first_angle, margin = cap
    dx, dy = x-centre[0], y-centre[1]
    distance = np.hypot(dx, dy)
    valid &= distance >= lower
    # Only the transition band needs a bearing lookup in the calibrated cap.
    uncertain = valid & (distance < upper)
    if uncertain.any():
        theta = (np.degrees(np.arctan2(dy[uncertain], dx[uncertain]))-first_angle) % 360
        valid[uncertain] = distance[uncertain] >= np.interp(theta, angles, radii)+margin
    return valid


class NativeRGBGrid:
    """Convert only the chroma-aligned rectangle needed by an image query."""

    def __init__(self, metadata, payload):
        self.width, self.height = metadata['width'], metadata['height']
        if (self.width, self.height) != (1100, 1100) or 'sYCC' not in metadata['colour_space']:
            raise ValueError('Expected the calibrated full-range planar YUV frame')
        self.y, self.cb, self.cr = planes_from_buffer(payload, self.width, self.height, metadata['stride'])
        self.sampler = None
        self.image_support = None
        self.visibility = None
        if os.environ.get('CARLTRON_SURVEY_SPARSE_RGB') == '1':
            from native_slot_kernels import library
            self.sampler = getattr(library(), 'sample_yuv420_rgb', None)
            if self.sampler is None:
                raise RuntimeError('The sparse RGB trial requires its compiled sampler')

    def sample(self, pixels, support):
        if self.sampler is not None:
            if self.image_support is not support:
                self.image_support = support
                self.visibility = visibility_parameters(support)
            valid = visible_native_samples(pixels, (self.height, self.width), self.visibility)
            # The native sampler reads only the interpolation neighbours. It
            # accepts frame coordinates directly, so no crop is needed.
            packed = pixels.astype(np.float32).reshape(-1, 1, 2)
            finite = np.isfinite(packed)
            if not finite.all():
                packed[~finite] = -32768.
            coordinates, phase = cv2.convertMaps(packed, None, cv2.CV_16SC2)
            values = np.empty(pixels.shape[:-1]+(3,), dtype=np.uint8)
            self.sampler(phase.size, coordinates.ctypes.data, phase.ctypes.data, self.y.ctypes.data,
                         self.cb.ctypes.data, self.cr.ctypes.data, self.y.strides[0], self.cb.strides[0],
                         0, 0, self.width, self.height, values.ctypes.data)
            return values, valid
        outside, cap = rgb_sample_visibility(pixels, support, (self.height, self.width))
        x, y = np.moveaxis(pixels.astype(np.float32), -1, 0)
        if not (np.isfinite(x).all() and np.isfinite(y).all()):
            x = np.where(np.isfinite(x),x,-32768.)
            y = np.where(np.isfinite(y),y,-32768.)
        # Include the interpolation neighbour and align the bounds to 4:2:0.
        x0 = min(self.width-2,max(0, int(np.floor(x.min())) & ~1))
        y0 = min(self.height-2,max(0, int(np.floor(y.min())) & ~1))
        x1 = max(x0+2,min(self.width,(int(np.floor(x.max()))+3) & ~1))
        y1 = max(y0+2,min(self.height,(int(np.floor(y.max()))+3) & ~1))
        span = (x1-x0,y1-y0)
        chroma = np.s_[y0//2:y1//2,x0//2:x1//2]
        cb = cv2.resize(self.cb[chroma],span,interpolation=cv2.INTER_NEAREST)
        cr = cv2.resize(self.cr[chroma],span,interpolation=cv2.INTER_NEAREST)
        rgb = cv2.cvtColor(cv2.merge((self.y[y0:y1,x0:x1],cr,cb)),cv2.COLOR_YCrCb2RGB)
        values = cv2.remap(rgb,x-x0,y-y0,cv2.INTER_LINEAR)
        return values, ~(outside | cap)


def sample_native_patch(metadata, payload, pixels, support):
    width, height = metadata["width"], metadata["height"]
    if (width, height) != (1100, 1100) or "sYCC" not in metadata["colour_space"]:
        raise ValueError("Expected the calibrated full-range planar YUV frame")
    outside, behind_cap = rgb_sample_visibility(pixels, support, (height, width))
    valid = ~(outside | behind_cap)
    x, y = np.moveaxis(np.where(valid[..., None], pixels, 0).astype(np.float32), -1, 0)
    base, fractional = cv2.convertMaps(x.copy(), y.copy(), cv2.CV_16SC2)
    left, top = np.moveaxis(base, -1, 0)
    columns = left[..., None]+np.array([0, 1, 0, 1])
    rows = top[..., None]+np.array([0, 0, 1, 1])
    luma, cb, cr = planes_from_buffer(payload, width, height, metadata["stride"])
    neighbours = np.stack((luma[rows, columns], cr[rows//2, columns//2], cb[rows//2, columns//2]), axis=-1)
    rgb = cv2.cvtColor(neighbours.reshape(-1, 4, 3), cv2.COLOR_YCrCb2RGB).reshape(neighbours.shape)
    # remap's linear interpolation uses 32 subdivisions per pixel. Apply it
    # after RGB conversion and clipping, as in the full-frame path.
    u = fractional % 32
    v = fractional // 32
    weights = np.stack(((32-u)*(32-v), u*(32-v), (32-u)*v, u*v), axis=-1)
    blended = (np.sum(rgb.astype(np.int32)*weights[..., None], axis=-2)+512)//1024
    return blended.astype(np.uint8), valid
