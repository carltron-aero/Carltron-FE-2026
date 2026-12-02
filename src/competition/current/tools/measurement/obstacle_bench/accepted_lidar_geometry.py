"""Project all returns from one accepted fit, with its midpoint and motion."""

import numpy as np

from continuous_vehicle_motion import constant_twist_motion
from lidar_calibration_models_v3 import corrections
from lidar_otos_causal_core import rotate


def registered_rays(metadata, payload):
    measured = np.frombuffer(payload, dtype='<f4')
    ids = np.flatnonzero(np.isfinite(measured) & (measured >= max(.059, metadata['range_min']))
                         & (measured < metadata['range_max']))
    raw = measured[ids]
    angles = metadata['angle_min']+ids*metadata['angle_increment']
    dr, da, _, _ = corrections('range-spline-angle', metadata['calibration'], raw, angles)
    dt = (metadata['stamp']-metadata['midpoint']) + (len(measured)-1-ids)*metadata['time_increment']
    prior = metadata['prior']
    pose = np.asarray(metadata['pose'])
    travel, turn = constant_twist_motion(dt, np.r_[rotate(prior[3:5], -prior[2]), prior[5]])
    heading = pose[2]+turn
    origin = (pose[:2] + rotate(travel, pose[2]) + rotate([.0975, 0.], heading)
              + dt[:, None]*np.asarray(metadata['velocity_delta']))
    angles = angles+da+heading
    direction = np.column_stack((np.cos(angles), np.sin(angles)))
    return origin, direction, raw+dr
