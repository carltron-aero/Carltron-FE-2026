"""Alternative floor and full-face estimators for the recorded survey."""

import math

import cv2
import numpy as np

from analyze_obstacle_height import LENS_HEIGHT, U, V, decode, rotation, through_square
from native_slot_kernels import library
from sign_height_observation import colour_scores, height_class, projected_columns, sample_colours


WIDTHS = np.arange(-.065,.0651,.0025)
HEIGHTS = np.arange(-.005,.1976,.0025)
FLOOR_ROWS = (np.arange(100)[:,None] >= 52) & (np.arange(100)[:,None] <= 65)
FLOOR_BAND = slice(52, 66)
AXIAL_CODE_M = decode(np.arange(256, dtype=np.uint8), axial=True)


def dynamic_floor(frame, turn, nominal, *, trace=None, fast=False, native=False):
    """Fit floor pitch and roll at the measured lens height, with a calibrated prior."""
    codes = np.rot90(frame[0],turn)
    prior = np.asarray(nominal["coefficients"][:2])
    section = FLOOR_BAND if fast else slice(None)
    codes = codes[section]
    u, v = U[section], V[section]
    if native:
        handle = library()
        if handle is None or not hasattr(handle, "fit_depth_floor") or not fast:
            raise ValueError("The fast native floor needs the updated depth kernel")
        output = np.empty(4)
        samples = np.zeros(frame.shape[-2:], dtype=bool)
        band = np.ascontiguousarray(codes)
        count = handle.fit_depth_floor(band.ctypes.data, u.ctypes.data, v.ctypes.data,
                                       AXIAL_CODE_M.ctypes.data, LENS_HEIGHT, *prior,
                                       samples[section].ctypes.data, output.ctypes.data)
        if count >= 0:
            if trace is not None:
                trace["floor_samples"] = samples
            if count:
                return dict(coefficients=output[:2].tolist(), samples=count, residual_mm=float(output[2]),
                            nominal_residual_mm=float(output[3]))
            return None
    depth = AXIAL_CODE_M[codes] if fast else decode(codes, axial=True)
    residual = LENS_HEIGHT + depth*(v-prior[0]-prior[1]*u)
    selected = (codes>0) & (codes<255) & (depth>.12) & (depth<.85) & (abs(residual)<.014)
    if not fast:
        selected &= FLOOR_ROWS
    if trace is not None:
        samples = np.zeros(frame.shape[-2:], dtype=bool)
        samples[section] = selected
        trace["floor_samples"] = samples
    z, horizontal = depth[selected], u[selected]
    if z.size < 80 or np.ptp(horizontal) < .60 or np.ptp(z) < .10:
        return None
    observed = z*v[selected]+LENS_HEIGHT
    zh = z*horizontal
    predictors = np.column_stack((z,zh))
    candidate = prior
    for _ in range(3):
        actual = observed-predictors@candidate
        weight = 1/np.maximum(.003,abs(actual))
        if fast:
            a, b, c = np.dot(weight*z,z), np.dot(weight*z,zh), np.dot(weight*zh,zh)
            e, f = np.dot(weight*z,observed), np.dot(weight*zh,observed)
            determinant = a*c-b*b
            if determinant <= np.finfo(float).eps*a*c:
                return dynamic_floor(frame, turn, nominal, trace=trace)
            candidate = np.array([(c*e-b*f)/determinant, (a*f-b*e)/determinant])
        else:
            weighted = predictors*np.sqrt(weight)[:,None]
            candidate = np.linalg.lstsq(weighted,observed*np.sqrt(weight),rcond=None)[0]
    original = abs(observed-predictors@prior)
    remaining = abs(observed-predictors@candidate)
    supported = remaining < .006
    if (np.max(abs(candidate-prior)) > .024 or np.count_nonzero(supported) < .70*len(z)
            or np.median(remaining) > min(.0045,np.median(original))):
        return None
    return dict(coefficients=candidate.tolist(), samples=len(z),
                residual_mm=float(1000*np.median(remaining)), nominal_residual_mm=float(1000*np.median(original)))


def depth_face(frame, pose, goal, side, calibration, fitted_floor):
    """Measure the supported face interior before estimating its upper edge."""
    if frame is None:
        return {}
    samples, _ = frame
    turn, nominal = calibration
    pitch, roll = (fitted_floor or nominal)["coefficients"][:2]
    xy, h = pose
    sign = 1 if side=="left" else -1
    centre = xy + np.array([.1741,sign*.02275])@rotation(h)
    lens_yaw = h + sign*math.radians(29)
    axial, lateral = (goal-centre)@rotation(-lens_yaw)
    if not .18 <= axial <= 1.65 or abs(lateral)>axial*math.tan(math.radians(33)):
        return {}
    rays = np.column_stack((np.ones(100),U[0]))@rotation(lens_yaw)
    columns, front, _ = through_square(centre,rays,goal,.028)
    if columns.sum()<2:
        return {}
    codes = np.rot90(samples[0],turn)
    raw_depth = decode(codes,axial=True)
    elevation = V-pitch-roll*U
    visible = (codes>0)&(codes<255)&columns
    expected_height = LENS_HEIGHT + elevation*np.where(columns,front,0.)
    distance_error = raw_depth-front
    body = visible & (expected_height>=.010)&(expected_height<=.035)&(abs(distance_error)<.045)
    if body.sum()<4 or np.count_nonzero(body.any(axis=0))<2:
        return {}
    offset = float(np.median(distance_error[body]))
    calibrated_depth = np.where(columns,front+offset,0.)
    reconstructed = LENS_HEIGHT + elevation*calibrated_depth
    fence = .021+.012*axial
    mask = visible & (abs(distance_error-offset)<fence) & (reconstructed>.006)&(reconstructed<.21)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype("uint8"))
    choices = [i for i in range(1,count) if stats[i,cv2.CC_STAT_HEIGHT]>=3 and (body&(labels==i)).sum()>=4]
    if not choices:
        return {}
    cluster = labels==max(choices,key=lambda i: (body&(labels==i)).sum())
    support = cluster.sum(axis=1)
    rows = np.flatnonzero((support>=2)&(np.r_[support[1:],0]>=2))
    if not len(rows):
        return {}
    row = rows[0]
    top = float(np.median(reconstructed[row,cluster[row]]))
    # Pixel quantization and uncertainty in the solid face range both grow
    # in metric height as the target recedes from a 100 x 100 sensor.
    budget = .008 + axial/86.6 + abs(top-LENS_HEIGHT)*.024/axial
    return dict(height_class=height_class(top-budget,top+budget),top_mm=1000*top,
                near_face_offset_mm=1000*offset, supported_pixels=int(cluster.sum()))


def rgb_face(img, lens, centre, *, trace=None, sampler=None):
    """Look for a single base-connected, plausible-width face near a predicted slot."""
    distance = float(np.linalg.norm(centre))
    radial = centre/distance
    across = np.array([-radial[1],radial[0]])
    front = centre-.024*radial
    pixels = projected_columns(front + WIDTHS[:,None]*across, HEIGHTS, lens)
    if sampler is None:
        colours, valid = sample_colours(img,pixels,lens["image_support"])
    else:
        sampled, valid = sampler(pixels, lens['image_support'])
        colours = colour_scores(sampled)
    if trace is not None:
        trace.update(pixels=pixels, valid=valid, heights=HEIGHTS)
    centre_col = (len(WIDTHS)-1)/2
    edge_distance = float(np.linalg.norm(pixels[35,int(centre_col)]-pixels[36,int(centre_col)]))
    if edge_distance <= 0.:
        return {}
    candidates = []
    for channel, label in enumerate(("red","green")):
        colour = colours[:,:,channel]
        mask = (colour > (.13 if label=="red" else .09)) & valid
        count, components, stats, _ = cv2.connectedComponentsWithStats(mask.astype("uint8"))
        for index in range(1,count):
            left, bottom, width, height, area = stats[index]
            if not (bottom <= 12 and 11 <= width <= 33 and height >= 14 and area >= .50*width*height
                    and abs(left+width/2-centre_col) <= 11 and bottom+height < len(HEIGHTS)-2):
                continue
            component = components==index
            upper_rows = np.flatnonzero(component.sum(axis=1) >= max(4,int(.4*width)))
            if not len(upper_rows):
                continue
            top = float(HEIGHTS[upper_rows[-1]])
            # A background of the same colour must leave a measurable contour.
            surround = cv2.dilate(component.astype("uint8"),np.ones((3,5),np.uint8)).astype(bool)
            surround &= valid & ~component
            if surround.sum() < 12:
                continue
            contrast = float(np.median(colour[component])-np.median(colour[surround]))
            if contrast < .085:
                continue
            padding = .006+3*.0025/edge_distance+.025*abs(top-lens["fixed_height_m"])/distance
            candidates.append(dict(colour=label,height_m=top, height_class=height_class(top-padding,top+padding),
                                   width_mm=width*2.5, base_mm=float(HEIGHTS[bottom]*1000),
                                   lateral_mm=(left+width/2-centre_col)*2.5, contrast=contrast))
            if trace is not None:
                trace["component"] = component
    if len(candidates) != 1:
        return {}
    return candidates[0]
