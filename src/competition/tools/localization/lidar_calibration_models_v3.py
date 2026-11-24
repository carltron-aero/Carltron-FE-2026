"""Small fixed sensor calibration families, independent of reference lookup."""
import numpy as np


KNOTS = np.array([.06, .2, .4, .8, 1.5, 3., 5.])
FAMILIES = {
    'range-angle': dict(bounds=[.07, .05, .2, np.radians(5)], priors=[.04, .03, .1, np.radians(4)]),
    'range-angle-xy': dict(bounds=[.07, .05, .2, np.radians(5), .03, .03],
        priors=[.04, .03, .1, np.radians(4), .01, .01]),
    'range-angle-harmonic2': dict(bounds=[.07, .05, .2, np.radians(5), np.radians(1), np.radians(1)],
        priors=[.04, .03, .1, np.radians(4), np.radians(.2), np.radians(.2)]),
    'range-spline-angle': dict(bounds=[.07]*7+[np.radians(5)], priors=[.03]*7+[np.radians(4)]),
    'range-angle-time': dict(bounds=[.07, .05, .2, np.radians(5), .05],
        priors=[.04, .03, .1, np.radians(4), .02]),
}


def corrections(name, p, ranges, angles):
    """Return additive range/azimuth, body XY and beam-clock corrections."""
    r = np.asarray(ranges)
    a = np.asarray(angles)
    if name == 'range-spline-angle':
        dr = np.interp(r, KNOTS, p[:7])
        da = np.full_like(a, p[7])
    else:
        dr = p[0] + p[1]*r + p[2]*np.maximum(0., .5-r)
        da = np.full_like(a, p[3])
    if name == 'range-angle-harmonic2':
        da = da + p[4]*np.sin(2*a) + p[5]*np.cos(2*a)
    xy = np.asarray(p[4:6]) if name == 'range-angle-xy' else np.zeros(2)
    dt = p[4] if name == 'range-angle-time' else 0.
    return dr, da, xy, dt


def normal_residual(name, p, rays, velocity, omega, lidar_xy):
    """Training residual: fixed associations, first-order reference motion."""
    r, a, h = rays[:, 3], rays[:, 9], rays[:, 10]
    dr, da, dxy, dt = corrections(name, p, r, a)
    angle = a+h
    old_x = np.cos(h)*lidar_xy[0]-np.sin(h)*lidar_xy[1] + r*np.cos(angle)
    old_y = np.sin(h)*lidar_xy[0]+np.cos(h)*lidar_xy[1] + r*np.sin(angle)
    h2 = h+omega*dt
    x = velocity[:, 0]*dt + np.cos(h2)*(lidar_xy[0]+dxy[0])-np.sin(h2)*(lidar_xy[1]+dxy[1]) + (r+dr)*np.cos(a+h2+da)
    y = velocity[:, 1]*dt + np.sin(h2)*(lidar_xy[0]+dxy[0])+np.cos(h2)*(lidar_xy[1]+dxy[1]) + (r+dr)*np.sin(a+h2+da)
    return rays[:, 7] + np.where(rays[:, 2].astype(int)%2 == 0, y-old_y, x-old_x)


def penalties(name, p):
    priors = np.asarray(FAMILIES[name]['priors'])
    extra = []
    if name == 'range-spline-angle':
        # Mild curvature prior and an explicit monotone-range penalty. End
        # extrapolation is constant, not an unconstrained high-order polynomial.
        slopes = np.diff(p[:7])/np.diff(KNOTS)
        extra.extend(np.diff(slopes)/.1)
        extra.extend(np.minimum(0., 1+slopes-.5)/.05)
    return np.r_[p/priors, extra]
