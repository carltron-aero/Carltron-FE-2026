"""Absolute pose consistency diagnostics from independent wall sectors."""
import numpy as np

from lidar_calibration_models_v3 import corrections
from lidar_otos_causal_core import rotate
from lidar_wall_template import SENSOR_X,WALL_AXIS,WALL_PLANE,geometry


def wall_residuals(scan,pose,calibration,*,beam_motion=None,beam_dt=None,velocity=None):
    bearing,ranges,_ = scan.T
    dr,da,_,_ = corrections('range-spline-angle',calibration,ranges,bearing)
    points = np.column_stack(((ranges+dr)*np.cos(bearing+da)+SENSOR_X,(ranges+dr)*np.sin(bearing+da)))
    if beam_motion is not None:
        points = rotate(points,beam_motion[1])+beam_motion[0]
    world = rotate(points,pose[2])+pose[:2]
    if velocity is not None:
        world += beam_dt[:,None]*velocity
    ray = world-(pose[:2]+rotate(np.array([SENSOR_X,0.]),pose[2]))
    directions = np.arctan2(ray[:,1],ray[:,0])-pose[2]
    predicted,cosine,_,along,edge,wall = geometry(directions,pose)
    axes = WALL_AXIS[wall]
    error = world[np.arange(len(world)),axes]-WALL_PLANE[wall]
    valid = (wall<4)&(edge>.12)&(predicted>.055)&(predicted<4.2)&(cosine>.35)
    result = []
    for number in range(4):
        selected = valid&(wall==number)
        if selected.sum()<14:
            continue
        locations = np.floor(along[selected]/.12).astype(int)
        e = error[selected]
        medians = np.array([np.median(e[locations==k]) for k in np.unique(locations)
                            if np.sum(locations==k)>=3])
        if len(medians)<5:
            continue
        result.append(dict(wall=number,axis=int(WALL_AXIS[number]),sectors=len(medians),
            signed_median_mm=float(np.median(medians)*1000.),
            p80_mm=float(np.percentile(abs(medians),80)*1000.)))
    return result


def integrity_summary(walls):
    if not walls:
        return dict(axes=0,walls=0,opposing_axis_disagreement_mm=None,worst_wall_p80_mm=None)
    by_axis = [[w for w in walls if w['axis']==axis] for axis in (0,1)]
    conflicts = [abs(group[0]['signed_median_mm']-group[1]['signed_median_mm'])
                 for group in by_axis if len(group)==2]
    return dict(axes=sum(bool(g) for g in by_axis),walls=len(walls),
                opposing_axis_disagreement_mm=max(conflicts,default=None),
                worst_wall_p80_mm=max(w['p80_mm'] for w in walls))
