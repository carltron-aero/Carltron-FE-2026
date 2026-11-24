"""Forward model of the wall shape returned by a planar LiDAR."""
import numpy as np

from lidar_calibration_models_v3 import corrections
from lidar_otos_causal_core import WALLS
from lidar_weighted_fit_v3 import fit as fit_points


MODES = ('range','incidence','bearing','joint','field','frozen-incidence','frozen-weighted','frozen-shape')
RANGE_KNOTS = np.log([.06,.10,.15,.23,.34,.50,.75,1.05,1.45,2.,2.8,4.3])
INCIDENCE_KNOTS = np.radians([-78,-65,-50,-35,-18,0,18,35,50,65,78])
FIELD_KNOTS = np.linspace(0.,3.,16)
WALL_AXIS = (WALLS[:,1]==WALLS[:,3]).astype(int)
ROW = np.arange(len(WALLS))
WALL_PLANE = WALLS[ROW,WALL_AXIS]
WALL_LO = np.minimum(WALLS[ROW,1-WALL_AXIS],WALLS[ROW,3-WALL_AXIS])
WALL_HI = np.maximum(WALLS[ROW,1-WALL_AXIS],WALLS[ROW,3-WALL_AXIS])
SENSOR_X = .0975


def geometry(bearing,pose,wall=None,*,origins=None):
    """Find expected intersections, or evaluate a previously selected wall."""
    x,y,h = pose
    origin = np.array([x+SENSOR_X*np.cos(h),y+SENSOR_X*np.sin(h)]) if origins is None else origins
    rays = np.column_stack((np.cos(bearing+h),np.sin(bearing+h)))
    if wall is None:
        n = rays[:,WALL_AXIS]
        t = rays[:,1-WALL_AXIS]
        expected = np.full(n.shape,np.inf)
        np.divide(WALL_PLANE-origin[...,WALL_AXIS],n,out=expected,where=abs(n)>1e-8)
        along = origin[...,1-WALL_AXIS]+t*np.where(np.isfinite(expected),expected,0.)
        eligible = (expected>0.)&(along>=WALL_LO)&(along<=WALL_HI)
        wall = np.argmin(np.where(eligible,expected,np.inf),axis=1)
    axis = WALL_AXIS[wall]
    rows = np.arange(len(wall))
    n = rays[rows,axis]
    t = rays[rows,1-axis]
    origin_normal = origin[axis] if origin.ndim==1 else origin[rows,axis]
    origin_along = origin[1-axis] if origin.ndim==1 else origin[rows,1-axis]
    expected = (WALL_PLANE[wall]-origin_normal)/np.where(abs(n)>1e-8,n,np.inf)
    along = origin_along+expected*t
    cosine = abs(n)
    incidence = np.arctan2(t*np.sign(n)*(1-2*axis),cosine)
    edge = np.minimum(along-WALL_LO[wall],WALL_HI[wall]-along)
    return expected,cosine,incidence,along,edge,wall


def hats(values, knots):
    index = np.clip(np.searchsorted(knots,values)-1,0,len(knots)-2)
    weight = np.clip((values-knots[index])/(knots[index+1]-knots[index]),0.,1.)
    rows = np.arange(len(values))
    basis = np.zeros((len(values),len(knots)))
    basis[rows,index] = 1.-weight
    basis[rows,index+1] = weight
    return basis


def features(mode,bearing,expected,incidence,along,wall):
    span = hats(np.log(np.clip(expected,.06,4.3)),RANGE_KNOTS)
    blocks = [span]
    if mode in ('incidence','joint','field','frozen-incidence','frozen-weighted','frozen-shape'):
        angle = hats(incidence,INCIDENCE_KNOTS)
        blocks.append((span[:,:,None]*angle[:,None,:]).reshape(len(bearing),-1))
    if mode in ('bearing','joint','frozen-shape'):
        phase = bearing[:,None]*np.arange(1,11)
        # Short-period ripples may vary with range, but the penalty increases
        # with harmonic order to avoid learning sharp changes from one wall.
        harmonic = np.column_stack((np.sin(phase),np.cos(phase)))/np.sqrt(np.tile(np.arange(1,11),2))
        blocks.append((span[:,:,None]*harmonic[:,None,:]).reshape(len(bearing),-1))
    if mode=='field':
        field = hats(along,FIELD_KNOTS)
        identity = wall[:,None]==np.arange(4)
        blocks.append((identity[:,:,None]*field[:,None,:]).reshape(len(bearing),-1))
    return np.column_stack(blocks)


def observe(scan,pose):
    b,r,q = scan.T
    expected,cosine,incidence,along,edge,wall = geometry(b,pose)
    error = (r-expected)*cosine
    good = (wall<4)&(edge>.10)&(cosine>.23)&(expected>.06)&(expected<4.2)
    good &= abs(error)<.115
    return np.column_stack((b,r,expected,cosine,incidence,along,wall,error,q))[good]


def frozen_residual(bearing,measured,expected,incidence,calibration):
    dr,da,_,_ = corrections('range-spline-angle',calibration,measured,bearing)
    return (measured+dr)*np.cos(incidence+da)-expected*np.cos(incidence)


def learn(mode,groups,calibration=None):
    designs,labels,weights = [],[],[]
    for group in groups:
        for wall in np.unique(group[:,6]).astype(int):
            data = group[group[:,6]==wall]
            if len(data)<14:
                continue
            b,measured,expected,_,angle,along,w,error,_ = data.T
            if mode.startswith('frozen-'):
                error = frozen_residual(b,measured,expected,angle,calibration)
                if mode=='frozen-weighted':
                    error = np.log(np.clip(abs(error),.006,.10)/.020)
            designs.append(features(mode,b,expected,angle,along,w))
            labels.append(error)
            weights.append(np.full(len(error),1./len(error)))
    X,y,w = np.vstack(designs),np.concatenate(labels),np.concatenate(weights)
    ridge = np.eye(X.shape[1])*.09
    beta = np.zeros(X.shape[1])
    scale = .8 if mode=='frozen-weighted' else .014
    for _ in range(5):
        weight = w*np.minimum(1.,scale/np.maximum(abs(y-X@beta),1e-9))
        beta = np.linalg.solve(X.T@(weight[:,None]*X)+ridge,X.T@(weight*y))
    return beta


def predict(mode,beta,bearing,expected,incidence,along,wall):
    correction = features(mode,bearing,expected,incidence,along,wall)@beta
    return np.clip(correction,-.095,.095)


def close_wall_weight(pose):
    xy = pose[:2]+SENSOR_X*np.array([np.cos(pose[2]),np.sin(pose[2])])
    gap = np.min(np.r_[xy,3.-xy])
    value = np.clip((.35-gap)/.15,0.,1.)
    return value*value*(3.-2.*value)


def fit_corrected_points(scan,initial,beta,calibration,*,near_only=False):
    """Apply the learned wall-normal residual within the existing map fitter."""
    b,r,_ = scan.T
    dr,da,_,_ = corrections('range-spline-angle',calibration,r,b)
    calibrated = np.column_stack(((r+dr)*np.cos(b+da)+SENSOR_X,(r+dr)*np.sin(b+da)))
    pose = np.asarray(initial).copy()
    for _ in range(3):
        expected,cosine,incidence,along,edge,wall = geometry(b,pose)
        use = (wall<4)&(edge>.12)&(cosine>.30)&(expected>.065)&(expected<4.2)
        weight = close_wall_weight(pose) if near_only else 1.
        correction = predict('frozen-incidence',beta,b,expected,incidence,along,wall)
        normal_shift = np.zeros((len(b),2))
        i = np.flatnonzero(use)
        axis = WALL_AXIS[wall[i]]
        sign = np.sign(np.where(axis==0,np.cos(b[i]+pose[2]),np.sin(b[i]+pose[2])))
        normal_shift[i,axis] = weight*np.clip(correction[i],-.035,.035)*sign
        c,s = np.cos(pose[2]),np.sin(pose[2])
        body_shift = normal_shift@np.array([[c,-s],[s,c]])
        updated,quality = fit_points(calibrated-body_shift,pose,'huber6',
                                     np.array([SENSOR_X,0.]),outer_only=True)
        if not quality['accepted']:
            return pose,False
        if weight==0.:
            return updated,True
        delta = updated-pose
        delta[2] = (delta[2]+np.pi)%(2*np.pi)-np.pi
        pose = updated
        if np.linalg.norm(delta)<.0003:
            break
    return pose,True


def fit_pose(scan,initial,mode,beta,*,calibration=None):
    """Match the distorted scan to the forward wall model, using LiDAR alone."""
    b,r,_ = scan.T
    pose = np.asarray(initial).copy()
    for _ in range(7):
        expected,cosine,_,_,edge,wall = geometry(b,pose)
        raw = (r-expected)*cosine
        use = (wall<4)&(edge>.11)&(cosine>.28)&(expected>.07)&(expected<4.1)&(abs(raw)<.15)
        i = np.flatnonzero(use)
        if len(i)<40 or min(np.bincount(WALL_AXIS[wall[i]],minlength=2))<12:
            return pose,False
        a,m,w = b[i],r[i],wall[i]
        frozen = mode.startswith('frozen-')
        if frozen:
            dr,da,_,_ = corrections('range-spline-angle',calibration,m,a)

        def residual(p):
            e,c,s,u,_,_ = geometry(a,p,w)
            error = (m+dr)*np.cos(s+da)-e*c if frozen else (m-e)*c
            if mode in ('frozen-forward','straight-forward','frozen-weighted'):
                return error
            estimate = predict(mode,beta,a,e,s,u,w)
            if mode=='frozen-shape':
                estimate = np.clip(estimate,-.025,.025)*.65
            return error-estimate

        err = residual(pose)
        jac = np.column_stack([(residual(pose+d)-residual(pose-d))/.001 for d in np.eye(3)*.0005])
        weight = np.minimum(1.,.012/np.maximum(abs(err),1e-8))/np.bincount(w,minlength=4)[w]
        if mode=='frozen-weighted':
            e,_,s,u,_,_ = geometry(a,pose,w)
            log_error = features(mode,a,e,s,u,w)@beta
            weight *= np.clip(np.exp(-log_error),.40,2.50)
        information = jac.T@(weight[:,None]*jac)
        if np.linalg.eigvalsh(information)[0]<.03:
            return pose,False
        change = -np.linalg.solve(information,jac.T@(weight*err))
        pose += np.clip(change,[-.035,-.035,-.035],[.035,.035,.035])
        if np.linalg.norm(change)<.00015:
            break
    err = residual(pose)
    return pose,bool(np.median(abs(err))<.033 and np.percentile(abs(err),80)<.065)
