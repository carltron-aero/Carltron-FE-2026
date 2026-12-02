"""Evaluate obstacle-card visibility at recorded observation poses."""

import argparse
from collections import Counter
import csv
import io
import json
import math
from pathlib import Path
import re
import tarfile

import numpy as np

from obstacle_section_evidence import LAYOUTS, START_LAYOUTS
from score_obstacle_holds import ARCHIVES, read_inputs, slots


FOOTPRINT = np.array([[-.025,-.025],[-.025,.025],[.025,-.025],[.025,.025]])
FORWARD = {'bottom':np.array([-1.,0.]),'left':np.array([0.,1.]),
           'top':np.array([1.,0.]),'right':np.array([0.,-1.])}
MOUNTS = ((.1741,-.02275,-29.),(.1741,.02275,29.))


def hits_island(origin, endpoint):
    """Check an unobstructed line to a field point in the 1 m island model."""
    delta = endpoint-origin
    with np.errstate(divide='ignore',invalid='ignore'):
        bounds = np.array([(-.5-origin)/delta,(.5-origin)/delta])
    parallel = abs(delta)<1e-8
    if np.any(parallel & (abs(origin)>.5)):
        return False
    enter = np.where(parallel,-np.inf,np.min(bounds,axis=0)).max()
    leave = np.where(parallel,np.inf,np.max(bounds,axis=0)).min()
    return max(0.,enter) <= min(1.,leave)


def see_layout(centres, origin, yaw_deg, *, range_limit=1.5, half_view_deg=35.):
    seen = set()
    reasons = {}
    for slot,centre in centres.items():
        delta = centre+FOOTPRINT-origin
        distances = np.linalg.norm(delta,axis=1)
        bearing = (np.degrees(np.arctan2(delta[:,1],delta[:,0]))-yaw_deg+180)%360-180
        if min(distances)<.15 or max(distances)>range_limit:
            reasons[slot] = 'range'
            continue
        if max(abs(bearing))>half_view_deg:
            reasons[slot] = 'edge'
            continue
        if any(hits_island(origin,corner) for corner in centre+FOOTPRINT):
            reasons[slot] = 'island'
            continue
        for other,xy in centres.items():
            if other==slot or np.linalg.norm(xy-origin)>=np.linalg.norm(centre-origin):
                continue
            other_delta = xy+FOOTPRINT-origin
            reference = float(np.mean(bearing))
            other_angles = (np.degrees(np.arctan2(other_delta[:,1],other_delta[:,0]))-yaw_deg-reference+180)%360-180
            if abs(float(np.mean(other_angles))) > 90 or np.ptp(other_angles)>180:
                continue
            if min(bearing)-reference<=max(other_angles) and min(other_angles)<=max(bearing)-reference:
                reasons[slot] = 'sign_overlap'
                break
        if slot not in reasons:
            seen.add(slot)
    return seen,reasons


def evaluate(section, xy, heading_deg, sensors, distance, half_view):
    coords = {tuple(map(int,slot.split('_')[1:])):centre for slot,centre in slots(section)}
    layouts = START_LAYOUTS if section=='bottom' else LAYOUTS
    heading = math.radians(heading_deg)
    c,s = math.cos(heading),math.sin(heading)
    rotate = np.array([[c,s],[-s,c]])
    full, blind = [], []
    for layout in layouts:
        centres = {slot:coords[slot] for slot in sorted(layout)}
        served = set()
        evidence = {}
        for sx,sy,yaw in MOUNTS[:sensors]:
            origin = xy+np.array([sx,sy])@rotate
            seen,reasons = see_layout(centres,origin,heading_deg+yaw,range_limit=distance,half_view_deg=half_view)
            served |= seen
            for slot,why in reasons.items():
                evidence.setdefault(slot,[]).append(why)
        remaining = sorted(layout-served)
        # Straight-line room from the rear axle to the first occupied gate
        # is a diagnostic. The planner still has to check manoeuvre feasibility.
        available = min(float((p-xy)@FORWARD[section]) for p in centres.values())
        if remaining:
            blind.append(dict(layout=sorted(layout),missing=[(slot,evidence[slot]) for slot in remaining],
                              room_to_first_gate_m=available))
        else:
            full.append(dict(layout=sorted(layout),room_to_first_gate_m=available))
    return dict(total_layouts=len(layouts), full_layouts=len(full), misses=blind,
                minimum_room_at_covered_layouts_m=min((row['room_to_first_gate_m'] for row in full),default=None),
                unresolved_reasons=Counter(reason for row in blind for _,reasons in row['missing'] for reason in reasons))


def main(output):
    report = []
    poses = {}
    for run,hold in read_inputs():
        if run not in poses:
            poses[run] = recorded_poses(ARCHIVES[run])
        section = hold['section']
        xy = np.array([hold['rear_axle_x_m'],hold['rear_axle_y_m']])
        yaw = hold['heading_deg']
        row = dict(run=run,section=section,xy_m=xy.tolist(),heading_deg=yaw)
        for sensors in (1,2):
            row[f'{sensors}_nominal'] = evaluate(section,xy,yaw,sensors,1.5,35.)
            row[f'{sensors}_margin'] = evaluate(section,xy,yaw,sensors,1.35,30.)
        # Compare actual settled poses with near-in-time observed poses.
        # Never claim these passing samples are qualified stopping points.
        samples = [(int((t-hold['brake_t'])*1000),x,y,h) for t,x,y,h in poses[run]
                   if hold['brake_t']-.65 <= t <= hold['release_t']+.75]
        unique = {(round(x,2),round(y,2),round(h,1)) : t for t,x,y,h in samples}
        sweep = []
        for (x,y,h),t in unique.items():
            point = np.array([x,y])
            checks = [evaluate(section,point,h,sensors,1.5,35.) for sensors in (1,2)]
            margin = evaluate(section,point,h,2,1.35,30.)
            sweep.append(dict(offset_ms=t,xy_m=[x,y],heading_deg=h,
                              single_visible=checks[0]['full_layouts'],dual_visible=checks[1]['full_layouts'],
                              dual_margin=margin['full_layouts'],
                              room_to_first_legal_gate_m=min(float((centre-point)@FORWARD[section])
                                                            for _,centre in slots(section))))
        row['recorded_near_hold_poses'] = sweep
        report.append(row)
    (output/'corner-coverage.json').write_text(json.dumps(report,indent=2),encoding='utf-8')


def recorded_poses(path):
    fields = ('t','steering_tracking_x_m','steering_tracking_y_m','steering_tracking_heading_deg')
    with tarfile.open(path) as archive:
        member = next(m for m in archive.getmembers()
                      if re.fullmatch(r'1-clean/robot/20[^/]+/drive_debug_commands\.csv',m.name))
        with io.TextIOWrapper(archive.extractfile(member),encoding='utf-8') as stream:
            return [tuple(float(row[key]) for key in fields) for row in csv.DictReader(stream)
                    if all(row.get(key) for key in fields)]


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    main(parser.parse_args().output)
