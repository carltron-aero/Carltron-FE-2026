"""Fit a map pose at the scan midpoint with bounded residual sweep motion."""
import os
import numpy as np

from lidar_otos_causal_core import assignments, rotate, wrap

FINAL_RESIDUAL_SUMMARY = os.environ.get("CARLTRON_OPTIMIZED_MAP") == "1"


def fit_motion(points, time_from_midpoint, prior, *, velocity_sigma=.45,
               maximum_yaw_change_deg=6.,outer_only=False, point_weights=None,
               beam_origins=None, support_weighting=False):
    """Fit a nuisance velocity correction and marginalize it from pose support.

    Points already have nominal kinematic deskew. A fitted motion correction
    is internal to the scan; it is never fused as a second velocity measurement.
    """
    if support_weighting and (beam_origins is None or beam_origins.shape != points.shape):
        raise ValueError('Support weighting requires one origin per beam')
    pose = np.asarray(prior).copy()
    velocity = np.zeros(2)
    regularization = (.010/velocity_sigma)**2
    details = {}
    for _ in range(8):
        rotated = rotate(points,pose[2])
        world = rotated+pose[:2]+time_from_midpoint[:,None]*velocity
        walls,axes,residual,valid = assignments(world)
        if outer_only:
            valid &= walls<4
        ids = np.flatnonzero(valid)
        axis,wall,err = axes[ids],walls[ids],residual[ids]
        if len(ids)<40 or min(np.sum(axis==0),np.sum(axis==1))<12:
            return prior,dict(accepted=False,reason='insufficient-motion-fit-geometry',points=len(ids))
        count = np.bincount(wall,minlength=8)
        weight = np.minimum(1.,.006/np.maximum(abs(err),1e-8))/count[wall]
        row = np.arange(len(ids))
        if support_weighting:
            rays = points[ids]-beam_origins[ids]
            world_rays = rotate(rays,pose[2])
            incidence = abs(world_rays[row,axis])
            incidence /= np.maximum(np.linalg.norm(world_rays,axis=1),1e-8)
            sector = np.floor(np.degrees(np.arctan2(rays[:,1],rays[:,0]))/5.).astype(int)+36
            occupied = np.unique(wall*73+sector)//73
            sectors = np.bincount(occupied,minlength=8)
            weight *= np.maximum(.1,incidence**2)*np.minimum(1.,sectors[wall]/5.)
        if point_weights is not None:
            support = point_weights[ids]
            weight *= support * count[wall] / np.bincount(wall,weights=support,minlength=8)[wall]
        jac = np.zeros((len(ids),5))
        jac[row,axis] = 1.
        jac[:,2] = np.where(axis==0,-rotated[ids,1],rotated[ids,0])
        jac[row,axis+3] = time_from_midpoint[ids]
        info = jac.T@(weight[:,None]*jac)
        info[3:,3:] += np.eye(2)*regularization
        reduced = info[:3,:3]-info[:3,3:]@np.linalg.solve(info[3:,3:],info[3:,:3])
        eigen = np.linalg.eigvalsh(reduced)
        if eigen[0]<.01:
            return prior,dict(accepted=False,reason='degenerate-motion-fit-information')
        gradient = jac.T@(weight*err)
        gradient[3:] += regularization*velocity
        delta = -np.linalg.solve(info,gradient)
        pose += np.clip(delta[:3],[-.04,-.04,-np.radians(2.)],[.04,.04,np.radians(2.)])
        pose[2] = wrap(pose[2])
        velocity = np.clip(velocity+delta[3:],-.8,.8)
        if not FINAL_RESIDUAL_SUMMARY:
            details = dict(points=len(ids),walls=int((count>=8).sum()),
                median_residual_mm=float(np.median(abs(err))*1000),
                p80_residual_mm=float(np.percentile(abs(err),80)*1000),
                information_eigenvalues=eigen.tolist(),sweep_velocity_delta_mps=velocity.tolist())
        if np.linalg.norm(delta[:3])<1e-5 and np.linalg.norm(delta[3:])<.002:
            break
    if FINAL_RESIDUAL_SUMMARY:
        median, p80 = np.percentile(abs(err), (50, 80)) * 1000
        details = dict(points=len(ids), walls=int((count>=8).sum()), median_residual_mm=float(median),
                       p80_residual_mm=float(p80), information_eigenvalues=eigen.tolist(),
                       sweep_velocity_delta_mps=velocity.tolist())
    change = pose-prior
    change[2] = wrap(change[2])
    accepted = bool(np.linalg.norm(change[:2])<=.15 and abs(change[2])<=np.radians(maximum_yaw_change_deg)
                    and details['median_residual_mm']<18 and details['p80_residual_mm']<35)
    return pose,dict(details,accepted=accepted,reason='joint-motion-fit' if accepted else 'motion-fit-quality-or-step',
                     change_xyh=change.tolist())
