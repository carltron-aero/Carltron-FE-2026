"""Small causal map-matching prototype. Numeric sensor inputs only, no truth/I/O."""
import numpy as np


WALLS=np.array([[0,0,3,0],[3,0,3,3],[3,3,0,3],[0,3,0,0],
                [1,1,2,1],[2,1,2,2],[2,2,1,2],[1,2,1,1]],float)
_WALL_START = WALLS[:, :2]
_WALL_VECTOR = WALLS[:, 2:] - _WALL_START
_WALL_LENGTH_SQUARED = np.sum(_WALL_VECTOR * _WALL_VECTOR, axis=1)
_WALL_LENGTH = np.sqrt(_WALL_LENGTH_SQUARED)
_WALL_AXIS = (np.abs(_WALL_VECTOR[:, 1]) < .01).astype(int)


def wrap(a): return (a+np.pi)%(2*np.pi)-np.pi


def rotate(points,h):
    c,s=np.cos(h),np.sin(h); p=np.asarray(points)
    return np.stack((c*p[...,0]-s*p[...,1],s*p[...,0]+c*p[...,1]),axis=-1)


def field_pose(local,anchor):
    return np.r_[anchor[:2]+rotate(local[:2],anchor[2]),wrap(anchor[2]+local[2])]


def anchor_for(local,field):
    h=wrap(field[2]-local[2]); return np.r_[field[:2]-rotate(local[:2],h),h]


def past_pose(times,positions,velocities,query,max_prediction=.08):
    """Only the explicitly passed prefix is accessible. Never future samples."""
    query=np.atleast_1d(query)
    if not len(times) or query.min()<times[0] or query.max()>times[-1]+max_prediction:
        return None
    p=np.array(positions,copy=True); p[:,2]=np.unwrap(p[:,2])
    values=np.column_stack([np.interp(query,times,p[:,i]) for i in range(3)])
    ahead=query>times[-1]
    if ahead.any(): values[ahead]=p[-1]+(query[ahead]-times[-1])[:,None]*velocities[-1]
    values[:,2]=wrap(values[:,2])
    return values


def deskew(ranges,angle_min,angle_increment,point_times,history,reference_time,
           offset,point_cap=900):
    ranges=np.asarray(ranges); valid=np.isfinite(ranges)&(ranges>=.06)&(ranges<=8.)
    ids=np.flatnonzero(valid); valid_count=len(ids)
    if point_cap and len(ids)>point_cap: ids=ids[np.linspace(0,len(ids)-1,point_cap,dtype=int)]
    t,p,v=history
    query=np.r_[reference_time,np.asarray(point_times)[ids]]
    poses=past_pose(t,p,v,query)
    if poses is None: return None,dict(valid_points=valid_count,kept=len(ids),history_valid=False)
    angles=angle_min+ids*angle_increment
    points=np.column_stack((ranges[ids]*np.cos(angles),ranges[ids]*np.sin(angles)))
    body=rotate(points,offset[2])+offset[:2]
    local=poses[1:,:2]+rotate(body,poses[1:,2])
    relative=rotate(local-poses[0,:2],-poses[0,2])
    return (relative,poses[0]),dict(valid_points=valid_count,kept=len(ids),history_valid=True,
        prediction_ms=max(0.,float(query.max()-t[-1]))*1000)


def assignments(world):
    # Project onto the finite segments without building an N by wall by XY
    # array. Preserve the directed projection used by the endpoint checks.
    x, y = world[:, 0, None], world[:, 1, None]
    start_x, start_y = _WALL_START.T
    wall_x, wall_y = _WALL_VECTOR.T
    along = np.clip(((x - start_x) * wall_x + (y - start_y) * wall_y) / _WALL_LENGTH_SQUARED, 0., 1.)
    dx = x - (start_x + along * wall_x)
    dy = y - (start_y + along * wall_y)
    squared = dx * dx + dy * dy
    which = squared.argmin(axis=1)
    axis = _WALL_AXIS[which]
    rows = np.arange(len(world))
    residual = world[rows, axis] - _WALL_START[which, axis]
    fraction = along[rows, which]
    length = _WALL_LENGTH[which]
    # Exclude endpoint neighbourhoods where line normals are ambiguous.
    good = ((np.sqrt(squared[rows, which]) < .12)
            & (fraction * length > .035)
            & ((1. - fraction) * length > .035))
    return which, axis, residual, good


def robust_fit(points,prior,*,maximum_yaw_change_deg=6.):
    """8 bounded IRLS point-to-wall iterations, wall-balanced Huber loss."""
    pose=np.array(prior,copy=True); result={}
    for _ in range(8):
        rotated=rotate(points,pose[2]); world=rotated+pose[:2]
        walls,axis,residual,valid=assignments(world)
        if valid.sum()<40: return prior,dict(accepted=False,reason='few-map-support',points=int(valid.sum()))
        ids=np.flatnonzero(valid); r=residual[ids]; w=walls[ids]; ax=axis[ids]
        jac=np.zeros((len(ids),3)); jac[np.arange(len(ids)),ax]=1
        jac[:,2]=np.where(ax==0,-rotated[ids,1],rotated[ids,0])
        count=np.bincount(w,minlength=8)
        weights=np.minimum(1.,.012/np.maximum(abs(r),1e-8))/np.maximum(1,count[w])
        # More than one independent wall-normal direction is required for XY.
        if min(np.sum(ax==0),np.sum(ax==1))<12:
            return prior,dict(accepted=False,reason='single-normal-direction',points=len(ids))
        h=jac.T@(weights[:,None]*jac)
        if np.linalg.eigvalsh(h).min()<.01: return prior,dict(accepted=False,reason='degenerate-information')
        delta=-np.linalg.solve(h+np.eye(3)*1e-9,jac.T@(weights*r))
        delta[:2]=np.clip(delta[:2],-.04,.04); delta[2]=np.clip(delta[2],-np.radians(2),np.radians(2))
        pose+=delta; pose[2]=wrap(pose[2])
        result=dict(points=len(ids),walls=int((count>=8).sum()),median_residual_mm=float(np.median(abs(r))*1000),
                    p80_residual_mm=float(np.percentile(abs(r),80)*1000),information_eigenvalues=np.linalg.eigvalsh(h).tolist())
        if np.linalg.norm(delta[:2])<1e-5 and abs(delta[2])<1e-5: break
    change=pose-prior; change[2]=wrap(change[2])
    accepted=bool(np.linalg.norm(change[:2])<=.15 and abs(change[2])<=np.radians(maximum_yaw_change_deg)
                  and result.get('median_residual_mm',999)<18 and result.get('p80_residual_mm',999)<35)
    return pose,dict(result,accepted=accepted,reason='robust-map-fit' if accepted else 'fit-quality-or-step',
                     change_xyh=change.tolist())


class Localizer:
    def __init__(self,initial_local,initial_field,*,alpha=1.,xy_cap=.06,yaw_cap_deg=1.5):
        self.anchor=anchor_for(np.asarray(initial_local),np.asarray(initial_field))
        self.alpha=alpha; self.xy_cap=xy_cap; self.yaw_cap=np.radians(yaw_cap_deg)
        self.filtered=None

    def pose(self,local): return field_pose(local,self.anchor)

    def correct(self,points,local):
        prior=self.pose(local); candidate,quality=robust_fit(points,prior)
        if quality['accepted']:
            residual=candidate-prior; residual[2]=wrap(residual[2])
            self.filtered=residual if self.filtered is None else (1-self.alpha)*self.filtered+self.alpha*residual
            correction=self.filtered.copy(); correction[:2]=np.clip(correction[:2],-self.xy_cap,self.xy_cap)
            correction[2]=np.clip(correction[2],-self.yaw_cap,self.yaw_cap)
            self.anchor=anchor_for(local,prior+correction)
            self.filtered-=correction
            quality['applied_xyh']=correction.tolist()
        return quality
