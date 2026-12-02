"""Estimate absolute pose from complementary outer-wall observations."""
from dataclasses import dataclass

import numpy as np

from continuous_vehicle_motion import constant_twist_motion

from lidar_calibration_models_v3 import corrections
from lidar_joint_motion_fit import fit_motion
from lidar_otos_causal_core import rotate,wrap
from lidar_wall_integrity import integrity_summary, wall_residuals
from lidar_wall_template import SENSOR_X,WALL_AXIS,WALL_PLANE,geometry,predict
from lidar_weighted_fit_v3 import fit


@dataclass(frozen=True)
class WallObservation:
    wall: int
    axis: int
    distance: float
    shift: float
    lever: float
    yaw: float
    scatter: float
    spread: float
    coverage: int


def angle_sectors(bearings,width=np.radians(2.)):
    return np.floor((wrap(bearings)+np.pi)/width).astype(int)


def robust_line(x,y):
    center = float(np.median(x))
    design = np.column_stack((np.ones(len(x)),x-center))
    w = np.ones(len(x))
    beta = np.zeros(2)
    for _ in range(5):
        beta = np.linalg.lstsq(design*w[:,None],y*w,rcond=None)[0]
        e = y-design@beta
        w = np.sqrt(np.minimum(1.,.012/np.maximum(abs(e),1e-8)))
    scatter = 1.4826*np.median(abs(e-np.median(e)))
    return float(beta[0]),float(beta[1]),center,float(scatter)


def observe_walls(scan,points,pose,beta,*,correction='none',exclude=()):
    bearing,r,_ = scan.T
    expected,cosine,angle,along,edge,wall = geometry(bearing,pose)
    rotated = rotate(points,pose[2])
    world = rotated+pose[:2]
    axis = WALL_AXIS[wall]
    index = np.arange(len(bearing))
    residual = world[index,axis]-WALL_PLANE[wall]
    ray = bearing+pose[2]
    direction = np.where(axis==0,np.cos(ray),np.sin(ray))
    jac = np.where(axis==0,-rotated[:,1],rotated[:,0])
    if correction!='none':
        dr = predict('frozen-incidence',beta,bearing,expected,angle,along,wall)
        scale = np.clip((.42-expected*cosine)/.24,0.,1.) if correction=='near' else 1.
        residual -= np.sign(direction)*scale*np.clip(dr,-.045,.045)
    eligible = (wall<4)&(edge>.10)&(cosine>=.25)&(expected>.045)&(expected<4.2)&(abs(residual)<.235)
    # The raw point may be an inner wall hit or an edge even when the ray
    # from the initial pose intersects an outer wall first.
    eligible &= abs(r-expected)*cosine<.26
    sectors = angle_sectors(bearing)
    sensor = pose[:2]+rotate(np.array([SENSOR_X,0.]),pose[2])
    observations = []
    for number in range(4):
        if number in exclude:
            continue
        ids = np.flatnonzero(eligible&(wall==number))
        if len(ids)<9:
            continue
        s = sectors[ids]
        bins = [ids[s==k] for k in np.unique(s)]
        if len(bins)<6:
            continue
        lever,error = np.asarray([(np.median(jac[g]),np.median(residual[g])) for g in bins]).T
        span = float(np.ptp(np.percentile(lever,[10,90])))
        if span<.11:
            continue
        shift,yaw,center,scatter = robust_line(lever,error)
        a = int(WALL_AXIS[number])
        distance = abs(float(sensor[a]-WALL_PLANE[number]))
        observations.append(WallObservation(number,a,distance,shift,center,yaw,scatter,span,len(bins)))
    return observations


def wall_authority(observation,policy):
    o = observation
    if policy=='equal':
        return 1.,1.
    if policy=='competition':
        return (float(np.clip((o.distance-.33)/.11,0.,1.)),
                float(np.clip((o.distance-.90)/.20,0.,1.)))
    distance = float(np.clip((o.distance-.08)/.30,.08,1.))
    scatter = 1./(1.+(o.scatter/.016)**2)
    cover = min(1.,o.coverage/16)
    xy = distance*scatter*cover
    yaw = distance*scatter*cover*min(1.,(o.spread/.85)**2)
    if policy=='far':
        xy *= float(np.clip((o.distance-.15)/.24,0.,1.))
        yaw *= float(np.clip((o.distance-.25)/.35,0.,1.))
    return xy,yaw


def robust_average(values,weights,band):
    order = np.argsort(values)
    v,w = np.asarray(values)[order],np.asarray(weights)[order]
    if len(v)==2:
        # Two agreeing walls should average. When they disagree strongly,
        # retain the wall that had better independent support.
        if abs(v[1]-v[0])>band and max(w)>1.7*min(w):
            return float(v[np.argmax(w)])
        return float(np.average(v,weights=w))
    center = v[min(np.searchsorted(np.cumsum(w),.5*w.sum()),len(v)-1)]
    return float(np.average(v,weights=w*np.minimum(1.,band/np.maximum(abs(v-center),1e-8))))


def delta_from_walls(observations,policy):
    weighted = [(o,*wall_authority(o,policy)) for o in observations]
    headings = [(o.yaw,h) for o,x,h in weighted if h>.006 and o.spread>.22 and o.scatter<.075]
    if not headings:
        return None
    yaw = robust_average(*zip(*headings),np.radians(2.5))
    xy = []
    for axis in (0,1):
        shifts = [(o.shift-o.lever*yaw,x) for o,x,h in weighted
                  if o.axis==axis and x>.012 and o.scatter<.065]
        if not shifts:
            return None
        xy.append(robust_average(*zip(*shifts),.024))
    return -np.r_[xy,yaw]


def fit_consensus(scan,initial,calibration,beta=None,*,policy='reliable',correction='none',exclude=()):
    """Solve a local map match without applying any pose penalty from the seed."""
    angle,range_m,_ = scan.T
    dr,da,_,_ = corrections('range-spline-angle',calibration,range_m,angle)
    points = np.column_stack(((range_m+dr)*np.cos(angle+da)+SENSOR_X,
                             (range_m+dr)*np.sin(angle+da)))
    pose = np.asarray(initial,dtype=float).copy()
    observations = []
    for _ in range(9):
        observations = observe_walls(scan,points,pose,beta,correction=correction,exclude=exclude)
        delta = delta_from_walls(observations,policy)
        if delta is None:
            return pose,dict(accepted=False,reason='missing-observable-axis',observations=observations)
        pose += np.clip(delta,[-.05,-.05,-.045],[.05,.05,.045])
        pose[2] = wrap(pose[2])
        if np.linalg.norm(delta)<.00045:
            break
    observations = observe_walls(scan,points,pose,beta,correction=correction,exclude=exclude)
    remaining = delta_from_walls(observations,policy)
    accepted = bool(remaining is not None and np.linalg.norm(remaining[:2])<.018
                    and abs(remaining[2])<np.radians(2.)
                    and np.linalg.norm(pose[:2]-initial[:2])<.19
                    and abs(wrap(pose[2]-initial[2]))<np.radians(15))
    return pose,dict(accepted=accepted,reason='wall-consensus' if accepted else 'unresolved-wall-consensus',
                     observations=observations)


def refine_close_normal(scan,pose,*,calibration=None):
    """Use near-normal raw beams for close translation after a full pose fit."""
    bearing,ranges,_ = scan.T
    expected,cosine,incidence,_,edge,wall = geometry(bearing,pose)
    normal_range = ranges*cosine
    if calibration is not None:
        dr,da,_,_ = corrections('range-spline-angle',calibration,ranges,bearing)
        normal_range = (ranges+dr)*np.cos(incidence+da)
    sensor_distance = expected*cosine
    residual = normal_range-sensor_distance
    eligible = ((wall<4)&(edge>.12)&(abs(incidence)<np.radians(18.))
                &(ranges<.37)&(sensor_distance<.32)&(abs(residual)<.095))
    result = pose.copy()
    details = {}
    for number in range(4):
        ids = np.flatnonzero(eligible&(wall==number))
        if len(ids)<10:
            continue
        sector = angle_sectors(bearing[ids],np.radians(3.))
        values = np.array([np.median(residual[ids[sector==s]]) for s in np.unique(sector)])
        if len(values)<7:
            continue
        shift = float(np.median(values))
        spread = float(np.ptp(np.percentile(values,[15,85])))
        if spread>.019 or abs(shift)>.060:
            continue
        distance = float(np.median(normal_range[ids]))
        weight = float(np.clip((.30-distance)/.12,0.,1.))
        axis = WALL_AXIS[number]
        direction = np.cos(bearing[ids]+pose[2]) if axis==0 else np.sin(bearing[ids]+pose[2])
        result[axis] -= weight*np.sign(np.median(direction))*shift
        details[number] = dict(distance_m=distance,correction_m=weight*shift,scatter_m=spread,sectors=len(values))
    return result,details


def advance_pose_seed(pose, twist, elapsed):
    """Propagate an earlier onboard pose to the deskew reference time."""
    travel, turn = constant_twist_motion(elapsed, twist)
    xy = pose[:2] + rotate(travel, pose[2])
    return np.r_[xy, wrap(pose[2] + turn)]


def fit_absolute_wall_pose(scan,initial,calibration,*,close_normal=True,beam_motion=None,beam_dt=None,
                           distant_heading=False,support_weighting=False,outer_only=True,
                           velocity_sigma=.45,point_weights=None,parking_dividers=None):
    """Use a coarse pose for association and sweep motion only for deskew."""
    bearing,ranges,_ = scan.T
    dr,da,_,_ = corrections('range-spline-angle',calibration,ranges,bearing)
    points = np.column_stack(((ranges+dr)*np.cos(bearing+da)+SENSOR_X,
                             (ranges+dr)*np.sin(bearing+da)))
    if beam_motion is not None:
        translation,heading = beam_motion
        points = rotate(points,heading)+translation
    if parking_dividers is not None:
        left, right, depth = parking_dividers
        x, y = (rotate(points, initial[2]) + initial[:2]).T
        divider = ((left-.035 <= x) & (x <= left+.015)) | ((right-.015 <= x) & (x <= right+.035))
        keep = ~(divider & (.025 <= y) & (y <= depth+.015))
        scan, bearing, ranges, points = scan[keep], bearing[keep], ranges[keep], points[keep]
        if beam_motion is not None:
            translation, heading = translation[keep], heading[keep]
        if beam_dt is not None:
            beam_dt = beam_dt[keep]
        if point_weights is not None:
            point_weights = point_weights[keep]
        if len(points) < 40:
            return initial, dict(accepted=False, reason='insufficient-divider-masked-points', points=len(points))
    if beam_dt is None:
        mode = 'huber6-support' if support_weighting else 'huber6'
        pose,quality = fit(points,initial,mode,np.array([SENSOR_X,0.]),outer_only=outer_only,
                           maximum_yaw_change_deg=15.,point_weights=point_weights)
    else:
        origins = None
        if support_weighting:
            sensor = np.array([SENSOR_X,0.])
            origins = rotate(sensor,heading)+translation if beam_motion is not None else np.broadcast_to(sensor,points.shape)
        pose,quality = fit_motion(points,beam_dt,initial,outer_only=outer_only,maximum_yaw_change_deg=15.,
                                  beam_origins=origins,support_weighting=support_weighting,velocity_sigma=velocity_sigma,
                                  point_weights=point_weights)
    if distant_heading and quality['accepted'] and beam_motion is None:
        sensor = pose[:2]+rotate(np.array([SENSOR_X,0.]),pose[2])
        if np.min(np.r_[sensor,3.-sensor])<.30:
            observations = observe_walls(scan,points,pose,None)
            headings = [(o.yaw,w) for o in observations if o.distance>.40 and o.spread>.38
                        and (w:=wall_authority(o,'reliable')[1])>.05]
            if headings:
                adjustment = float(np.clip(robust_average(*zip(*headings),np.radians(2.5)),-.045,.045))
                revised = pose-np.array([0.,0.,adjustment])
                candidate,check = fit(points,revised,'huber6',np.array([SENSOR_X,0.]),
                                      outer_only=True,fixed_heading=True)
                if check['accepted']:
                    pose = candidate
                    quality['heading_adjustment_rad'] = -adjustment
    if close_normal and quality['accepted']:
        if beam_motion is not None:
            # Preserve raw ranges by transforming their endpoints separately.
            raw = np.column_stack((ranges*np.cos(bearing)+SENSOR_X,ranges*np.sin(bearing)))
            raw = rotate(raw,heading)+translation-np.array([SENSOR_X,0.])
            if beam_dt is not None and 'sweep_velocity_delta_mps' in quality:
                raw += beam_dt[:,None]*rotate(quality['sweep_velocity_delta_mps'],-pose[2])
            scan = np.column_stack((np.arctan2(raw[:,1],raw[:,0]),np.linalg.norm(raw,axis=1),scan[:,2]))
        pose,quality['normal'] = refine_close_normal(scan,pose)
    return pose,quality


def fit_verified_inner_pose(scan, initial, calibration, *, beam_motion, beam_dt):
    """Allow the inner map to contribute when its returns agree with the outer fit."""
    options = dict(beam_motion=beam_motion, beam_dt=beam_dt)
    outer, quality = fit_absolute_wall_pose(scan, initial, calibration, **options)
    if not quality['accepted'] or beam_motion is None:
        return outer, quality
    # Near the outer wall, use the independent close-normal update. Callers
    # testing the inner map must use the nominal rectangular field layout.
    sensor = outer[:2]+rotate([SENSOR_X,0.],outer[2])
    if np.min(np.r_[sensor,3.-sensor]) < .30:
        return outer, quality
    bearing, ranges, _ = scan.T
    dr, da, _, _ = corrections('range-spline-angle',calibration,ranges,bearing)
    translation, heading = beam_motion
    directions = bearing+da+heading
    origins = outer[:2]+rotate(translation+rotate([SENSOR_X,0.],heading),outer[2])
    expected, cosine, _, along, edge, walls = geometry(directions,outer,origins=origins)
    residual = ((ranges+dr)-expected)*cosine
    support = (walls>=4)&(edge>.08)&(cosine>.45)&(expected>0.)
    for wall in np.unique(walls[support]):
        selected = support & (walls==wall)
        if (np.count_nonzero(selected)>=12 and np.ptp(along[selected])>=.22 and
                np.median(abs(residual[selected]))<=.020 and
                np.percentile(abs(residual[selected]),80)<=.033):
            break
    else:
        return outer, quality
    candidate, match = fit_absolute_wall_pose(scan,initial,calibration,outer_only=False,**options)
    if (match['accepted'] and np.linalg.norm(candidate[:2]-outer[:2])<=.018 and
            abs(wrap(candidate[2]-outer[2]))<=np.radians(1.5)):
        return candidate, dict(match, inner_wall_supported=True)
    return outer, quality


def recover_absolute_wall_pose(scan, initial, calibration):
    """Retry ill-conditioned stationary starts with nearby pose hypotheses."""
    pose, quality = fit_absolute_wall_pose(scan, initial, calibration, distant_heading=True)
    if quality['accepted']:
        return pose, quality
    b, r, _ = scan.T
    dr, da, _, _ = corrections('range-spline-angle', calibration, r, b)
    points = np.column_stack(((r + dr) * np.cos(b + da) + SENSOR_X, (r + dr) * np.sin(b + da)))
    hypotheses = []
    # A seed can leave only one visible normal direction even though the scan
    # contains usable returns from perpendicular walls.
    for dx, dy in ((0., 0.), (.055, 0.), (-.055, 0.), (0., .055), (0., -.055)):
        for heading in (0., .087, -.087):
            if dx == dy == heading == 0.:
                continue
            trial, check = fit_absolute_wall_pose(
                scan, initial + [dx, dy, heading], calibration, distant_heading=True)
            if not check['accepted'] or np.linalg.norm(trial[:2] - initial[:2]) > .165:
                continue
            if abs(wrap(trial[2] - initial[2])) > np.radians(17):
                continue
            score = sweep_match_score(points, trial)
            if np.isfinite(score):
                hypotheses.append((score, trial, check))
    if not hypotheses:
        return pose, quality
    hypotheses.sort(key=lambda option: option[0])
    score, pose, check = hypotheses[0]
    # Near-tied but separated solutions are ambiguous, even when each fit
    # reports a small wall residual.
    if any(np.linalg.norm(other[:2] - pose[:2]) > .038
           for cost, other, _ in hypotheses[1:] if cost <= score + .0025):
        return pose, dict(check, accepted=False, reason='ambiguous-stationary-recovery')
    return pose, dict(check, recovered=True, recovery_score=score)


def sweep_match_score(points,pose,beam_dt=None,velocity_delta=None):
    """Score wall agreement on a fixed set of beams, including missed support."""
    world = rotate(points,pose[2])+pose[:2]
    if velocity_delta is not None:
        world += beam_dt[:,None]*np.asarray(velocity_delta)
    sensor = pose[:2]+rotate(np.array([SENSOR_X,0.]),pose[2])
    directions = world-sensor
    bearing = np.arctan2(directions[:,1],directions[:,0])-pose[2]
    expected,cosine,_,_,edge,wall = geometry(bearing,pose)
    axes = WALL_AXIS[wall]
    residual = np.abs(world[np.arange(len(world)),axes]-WALL_PLANE[wall])
    use = (wall<4)&(expected>.055)&(expected<4.25)&(edge>.11)&(cosine>.3)
    errors = []
    seen_axes = set()
    for number in range(4):
        group = residual[use&(wall==number)]
        if len(group)>=12:
            errors.append(float(np.mean(np.minimum(group,.09))))
            seen_axes.add(int(WALL_AXIS[number]))
    return float(np.mean(errors)) if len(seen_axes)==2 else np.inf


def fit_absolute_wall_pose_multistart(scan,initial,calibration,*,beam_motion,beam_dt):
    """Resolve large yaw-seed ambiguity by comparing independent wall support."""
    bearing,ranges,_ = scan.T
    dr,da,_,_ = corrections('range-spline-angle',calibration,ranges,bearing)
    body = np.column_stack(((ranges+dr)*np.cos(bearing+da)+SENSOR_X,(ranges+dr)*np.sin(bearing+da)))
    points = rotate(body,beam_motion[1])+beam_motion[0]
    candidates = []
    for offset in (0.,-.085,.085):
        seed = initial+np.array([0.,0.,offset])
        pose,q = fit_absolute_wall_pose(scan,seed,calibration,close_normal=False,
                                       beam_motion=beam_motion,beam_dt=beam_dt)
        if (q['accepted'] and np.linalg.norm(pose[:2]-initial[:2])<=.15
                and abs(wrap(pose[2]-initial[2]))<=np.radians(15.)):
            loss = sweep_match_score(points,pose,beam_dt,q.get('sweep_velocity_delta_mps'))
            if np.isfinite(loss):
                candidates.append((loss,pose,q))
    if not candidates:
        return initial,dict(accepted=False,reason='no-supported-local-hypothesis')
    loss,pose,q = min(candidates,key=lambda a:a[0])
    q['hypotheses'] = len(candidates)
    q['consistent_hypotheses'] = int(sum(
        np.linalg.norm(option[:2]-pose[:2]) <= .018 and abs(wrap(option[2]-pose[2])) <= np.radians(1.5)
        for _,option,_ in candidates))
    q['wall_agreement_m'] = loss
    return pose,q


def recover_moving_wall_pose(scan,initial,calibration,*,beam_motion,beam_dt):
    """Retry a rejected moving match only when independent walls support it."""
    pose,quality = fit_absolute_wall_pose_multistart(scan,initial,calibration,
                                                   beam_motion=beam_motion,beam_dt=beam_dt)
    if not quality['accepted']:
        return pose,quality
    wall_support = wall_residuals(scan,pose,calibration,beam_motion=beam_motion,beam_dt=beam_dt,
                                  velocity=quality.get('sweep_velocity_delta_mps'))
    evidence = integrity_summary(wall_support)
    conflict = evidence['opposing_axis_disagreement_mm']
    accepted = (quality['consistent_hypotheses'] >= 2 and quality['wall_agreement_m'] < .020 and
                evidence['axes'] == 2 and evidence['walls'] >= 3 and
                evidence['worst_wall_p80_mm'] < 36. and (conflict is None or conflict < 32.))
    return pose,dict(quality,accepted=accepted,wall_support=evidence,
                     reason='verified-multistart' if accepted else 'insufficient-recovery-wall-support')
