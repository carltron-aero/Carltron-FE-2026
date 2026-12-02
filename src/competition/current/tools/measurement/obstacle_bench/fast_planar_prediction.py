"""Small fixed-size equivalent of the survey's planar prediction kernel."""

import ctypes
import math
import os

import numpy as np


IDENTITY = np.eye(6)
POSITION = np.arange(3)
VELOCITY = POSITION+3

NATIVE_FILTER = (os.environ.get("CARLTRON_NATIVE_PLANAR_FILTER")
                 or os.environ.get("CARLTRON_SURVEY_NATIVE_FILTER"))
if NATIVE_FILTER:
    _kernel = ctypes.CDLL(NATIVE_FILTER)
    _kernel.planar_predict.argtypes = (ctypes.c_void_p, ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_int)
    _kernel.planar_predict.restype = None
    _kernel.planar_scalar_update.argtypes = (ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int, ctypes.c_double, ctypes.c_double)
    _kernel.planar_scalar_update.restype = None


def native_update(state, axes, z, covariance):
    if not NATIVE_FILTER:
        return False
    if isinstance(axes, dict) and not axes.get("pose_forward_velocity") and axes.get("body_velocity_axis") in (0, 1):
        axis = 6 + axes["body_velocity_axis"]
    elif (isinstance(axes, (list, tuple)) and len(axes) == 1
          and isinstance(axes[0], (int, np.integer)) and 0 <= axes[0] < 6):
        axis = axes[0]
    else:
        return False
    if not (isinstance(z, (tuple, list, np.ndarray)) and len(z) == 1):
        return False
    measured = float(z[0])
    covariance = np.asarray(covariance, float)
    if covariance.shape != (1, 1) or not math.isfinite(covariance[0, 0]) or covariance[0, 0] <= 0:
        raise ValueError('Positive definite measurement covariance required')
    posterior = state.P.copy()
    _kernel.planar_scalar_update(state.x.ctypes.data, posterior.ctypes.data, axis, measured, covariance[0, 0])
    state.P = posterior
    return True


def predict(state, stamp):
    dt = float(stamp)-state.t
    if dt < -1e-9:
        raise ValueError('Backwards prediction')
    if dt <= 0:
        return
    if NATIVE_FILTER:
        result, posterior = state.x.copy(), state.P.copy()
        _kernel.planar_predict(result.ctypes.data, posterior.ctypes.data, dt, state.xy_accel_variance,
                               state.coordinated_turn)
        state.x, state.P, state.t = result, posterior, float(stamp)
        return
    position, yaw = state.x[:2], state.x[2]
    vx, vy, rate = state.x[3:]
    jac = IDENTITY.copy()
    jac[POSITION, VELOCITY] = dt
    result = state.x.copy()
    if state.coordinated_turn:
        phi = rate*dt
        c, s = math.cos(phi), math.sin(phi)
        if abs(rate) < 1e-5:
            a, b = dt, rate*dt*dt/2
            da, db = -rate*dt**3/3, dt*dt/2
        else:
            a, b = s/rate, (1-c)/rate
            da = (rate*dt*c-s)/rate**2
            db = (rate*dt*s-(1-c))/rate**2
        result[0] = position[0]+a*vx-b*vy
        result[1] = position[1]+b*vx+a*vy
        result[3] = c*vx-s*vy
        result[4] = s*vx+c*vy
        jac[0,3], jac[0,4], jac[1,3], jac[1,4] = a,-b,b,a
        jac[0,5], jac[1,5] = da*vx-db*vy, db*vx+da*vy
        jac[3,3], jac[3,4], jac[4,3], jac[4,4] = c,-s,s,c
        jac[3,5], jac[4,5] = -dt*result[4], dt*result[3]
    else:
        result[0] += dt*vx
        result[1] += dt*vy
    result[2] = (yaw+rate*dt+math.pi)%(2*math.pi)-math.pi
    variance = np.array((state.xy_accel_variance, state.xy_accel_variance, 25.))
    covariance = jac@state.P@jac.T
    covariance[POSITION,POSITION] += variance*dt**3/3
    cross = variance*dt**2/2
    covariance[POSITION,VELOCITY] += cross
    covariance[VELOCITY,POSITION] += cross
    covariance[VELOCITY,VELOCITY] += variance*dt
    state.x, state.P, state.t = result, covariance, float(stamp)
