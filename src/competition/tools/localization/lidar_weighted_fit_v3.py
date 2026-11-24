"""Fixed robust-fit alternatives; pure numeric data and no reference access."""
import os
import numpy as np
from lidar_otos_causal_core import assignments, rotate, wrap, anchor_for, Localizer, robust_fit


CASES = ('control', 'huber6', 'cauchy8', 'range-noise', 'range-noise-cauchy8')
FINAL_RESIDUAL_SUMMARY = os.environ.get("CARLTRON_OPTIMIZED_MAP") == "1"


def fit(points, prior, mode, sensor_xy, *, maximum_yaw_change_deg=6., outer_only=False,
        fixed_heading=False, point_weights=None):
    if mode == 'control':
        return robust_fit(points, prior)
    pose = np.array(prior, copy=True)
    result = {}
    for _ in range(8):
        rotated = rotate(points, pose[2])
        world = rotated+pose[:2]
        walls, axis, residual, valid = assignments(world)
        if outer_only:
            valid &= walls<4
        if valid.sum() < 40:
            return prior, dict(accepted=False, reason='few-map-support', points=int(valid.sum()))
        ids = np.flatnonzero(valid)
        r, w, ax = residual[ids], walls[ids], axis[ids]
        jac = np.zeros((len(ids), 3))
        jac[np.arange(len(ids)), ax] = 1
        jac[:, 2] = np.where(ax == 0, -rotated[ids, 1], rotated[ids, 0])
        if fixed_heading:
            jac = jac[:, :2]
        count = np.bincount(w, minlength=8)
        if 'cauchy8' in mode:
            robust = 1/(1+(r/.008)**2)
        else:
            robust = np.minimum(1., (.006 if mode.startswith('huber6') else .012)/np.maximum(abs(r), 1e-8))
        weights = robust/np.maximum(1, count[w])
        if point_weights is not None:
            support = point_weights[ids]
            weights *= support * count[w] / np.bincount(w, weights=support, minlength=8)[w]
        if mode in ('huber6-incidence','huber6-support'):
            rays = points[ids]-sensor_xy
            directions = rotate(rays/np.maximum(np.linalg.norm(rays,axis=1)[:,None],1e-8),pose[2])
            cosine = abs(directions[np.arange(len(ids)),ax])
            # Preserve the original wall balancing, but assign lower
            # authority to walls supported chiefly by grazing beams.
            weights *= np.maximum(.10,cosine**2)
            if mode == 'huber6-support':
                # A few returns in one bearing sector do not carry the same
                # wall authority as broad support, even after wall balancing.
                bearings = np.arctan2(rays[:,1],rays[:,0])
                sectors = np.floor(np.degrees(bearings)/5.).astype(int)+36
                seen = np.unique(w*73+sectors)//73
                spread = np.bincount(seen,minlength=8)
                weights *= np.minimum(1.,count[w]/(.08*len(ids))) * np.minimum(1.,spread[w]/4.)
        if mode.startswith('range-noise'):
            vectors = points[ids]-sensor_xy
            distance = np.linalg.norm(vectors, axis=1)
            direction = rotate(vectors/np.maximum(distance[:, None], 1e-8), pose[2])
            incidence = np.maximum(.15, abs(direction[np.arange(len(ids)), ax]))
            variance = .004**2+(.004*distance/incidence)**2
            # Keep total geometric weight comparable to the unchanged rank gate.
            reliability = 1/variance
            reliability /= np.sum(reliability/np.maximum(1, count[w]))/np.sum(1/np.maximum(1, count[w]))
            weights *= reliability
        if min(np.sum(ax == 0), np.sum(ax == 1)) < 12:
            return prior, dict(accepted=False, reason='single-normal-direction', points=len(ids))
        hessian = jac.T@(weights[:, None]*jac)
        eigen = np.linalg.eigvalsh(hessian)
        if eigen[0] < .01:
            return prior, dict(accepted=False, reason='degenerate-information')
        delta = -np.linalg.solve(hessian+np.eye(jac.shape[1])*1e-9, jac.T@(weights*r))
        if fixed_heading:
            delta = np.r_[delta,0.]
        delta[:2] = np.clip(delta[:2], -.04, .04)
        delta[2] = np.clip(delta[2], -np.radians(2), np.radians(2))
        pose += delta
        pose[2] = wrap(pose[2])
        if not FINAL_RESIDUAL_SUMMARY:
            result = dict(points=len(ids), walls=int((count >= 8).sum()),
                median_residual_mm=float(np.median(abs(r))*1000),
                p80_residual_mm=float(np.percentile(abs(r), 80)*1000),
                information_eigenvalues=np.linalg.eigvalsh(hessian).tolist())
        if np.linalg.norm(delta[:2]) < 1e-5 and abs(delta[2]) < 1e-5:
            break
    if FINAL_RESIDUAL_SUMMARY:
        median, p80 = np.percentile(abs(r), (50, 80)) * 1000
        result = dict(points=len(ids), walls=int((count >= 8).sum()), median_residual_mm=float(median),
                      p80_residual_mm=float(p80), information_eigenvalues=eigen.tolist())
    change = pose-prior
    change[2] = wrap(change[2])
    accepted = bool(np.linalg.norm(change[:2]) <= .15 and abs(change[2]) <= np.radians(maximum_yaw_change_deg)
        and result.get('median_residual_mm', 999) < 18 and result.get('p80_residual_mm', 999) < 35)
    return pose, dict(result, accepted=accepted, reason='robust-map-fit' if accepted else 'fit-quality-or-step',
        change_xyh=change.tolist())


def localizer(mode, sensor_xy):
    class WeightedLocalizer(Localizer):
        def correct(self, points, local):
            prior = self.pose(local)
            candidate, quality = fit(points, prior, mode, sensor_xy)
            if quality['accepted']:
                residual = candidate-prior
                residual[2] = wrap(residual[2])
                self.filtered = residual if self.filtered is None else (1-self.alpha)*self.filtered+self.alpha*residual
                correction = self.filtered.copy()
                correction[:2] = np.clip(correction[:2], -self.xy_cap, self.xy_cap)
                correction[2] = np.clip(correction[2], -self.yaw_cap, self.yaw_cap)
                self.anchor = anchor_for(local, prior+correction)
                self.filtered -= correction
                quality['applied_xyh'] = correction.tolist()
            return quality
    return WeightedLocalizer
