"""Continuous kinematic scan motion, excluding map-correction pose jumps.

Constant world-turn velocity at the scan reference is an approximation to the
short within-scan trajectory, not an IMU preintegration implementation.
Absolute XY corrections cannot create motion here: only velocity/yaw-rate do.
"""
import numpy as np
from lidar_otos_causal_core import rotate


def constant_twist_motion(time_offsets, body_twist):
    """Integrate body-frame velocity and yaw rate over signed time offsets."""
    dt = np.asarray(time_offsets, dtype=float)
    twist = np.asarray(body_twist, dtype=float)
    turn = dt * twist[2]
    duration = dt * np.sinc(turn / (2 * np.pi))
    return rotate(duration[..., None] * twist[:2], turn / 2), turn


def continuous_deskew(body_points,beam_times,reference_time,state):
    body_points=np.asarray(body_points,float);dt=np.asarray(beam_times,float)-reference_time
    state=np.asarray(state,float);omega=state[5]
    velocity_body=rotate(state[3:5],-state[2])
    phi=omega*dt
    # np.sinc(x)=sin(pi*x)/(pi*x); stable around zero, including stationary data.
    duration_sinc=dt*np.sinc(phi/(2*np.pi))
    displacement=duration_sinc[:,None]*rotate(np.broadcast_to(velocity_body,(len(dt),2)),phi/2)
    return rotate(body_points,phi)+displacement
