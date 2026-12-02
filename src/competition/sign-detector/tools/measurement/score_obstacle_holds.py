"""Score saved physical observation holds before feeding evidence to a planner."""

import argparse
import base64
from collections import Counter
import csv
import json
import math
from pathlib import Path
import re
import sys
import tarfile

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / part) for part in ('tmp/pdf-marker-deps', 'tools/localization')]
import cv2
from native_colour import bgr_from_yuv420, planes_from_buffer
from session import read_records
from sign_height_observation import estimate, near_face, projected_columns, sample_colours


LENS = ROOT / 'publication/Carltron-FE-2026/models/simulink/full-mission/field-test/camera/lens.json'


def slots(section):
    for row in (60,) if section == 'bottom' else (40, 60):
        d = 1.5 - row/100
        for gate, along in zip((0, 50, 100), (-.5, 0., .5)):
            xy = dict(bottom=(along, -d), left=(-d, along), top=(along, d), right=(d, along))[section]
            yield f'{section}_{row}_{gate}', np.asarray(xy)


def stable_value(values, total):
    if not total or not values:
        return None
    winner, votes = Counter(values).most_common(1)[0]
    return winner if votes >= max(3, math.ceil(.60*total)) else None


def depth_blob(mask, minimum_area):
    count, _, stats, _ = cv2.connectedComponentsWithStats(mask.astype('uint8'), connectivity=8)
    return any(w >= 2 and h >= 2 and area >= minimum_area for x,y,w,h,area in stats[1:count])


def score_depth(frames, centre):
    """Original bearing-only baseline. Use analyze_obstacle_height for upright geometry."""
    delta = centre - [.1741, -.02275]
    distance = float(np.linalg.norm(delta))
    angle = math.atan2(*delta[::-1]) + math.radians(29)
    angle = math.remainder(angle, 2*math.pi)
    # The mechanical mount angles are priors. Row limits are deliberately
    # omitted in this ablation because pitch, lens height and axial scale are unverified.
    if not frames or not (.18 <= distance <= 1.5 and abs(angle) < math.radians(35)):
        return distance, math.degrees(angle), None, None, None, False
    columns = np.arctan((49.5-np.arange(100))*math.tan(math.radians(35))/50)
    half_width = math.atan2(.035, distance)
    tight = abs(columns-angle) <= half_width+math.radians(2.)
    wide = abs(columns-angle) <= half_width+math.radians(5.)
    expected = distance-.025
    codes = np.stack(frames)
    decoded = (codes.astype(float)/5.1)**2/1000
    valid = (codes!=0)&(codes!=255)
    tight_masks = valid & (abs(decoded-expected) < .065) & tight
    wide_masks = valid & (abs(decoded-expected) < max(.09,.10*distance)) & wide
    # A range match alone also matches slant range to the floor. In this
    # ablation require reproducible foreground separation on both sides.
    delta_angle = columns-angle
    flank = (abs(delta_angle)>=1.5*half_width) & (abs(delta_angle)<=3.5*half_width)
    near_pixels = abs(delta_angle)<=1.15*half_width
    flank_far = valid & (decoded >= expected+.10)
    left_free = np.count_nonzero(flank_far & flank & (delta_angle<0),axis=2)>=2
    right_free = np.count_nonzero(flank_far & flank & (delta_angle>0),axis=2)>=2
    foreground_masks = wide_masks & near_pixels & (left_free & right_free)[...,None]
    required = max(3, math.ceil(.60*len(codes)))
    # A repeated compact return must survive a majority of frames at a fixed
    # pixel, as well as having sufficient area in individual frames.
    def votes(masks):
        count = sum(depth_blob(m, 4) for m in masks)
        if not depth_blob(np.count_nonzero(masks,axis=0)>=required, 4):
            return 0
        return count
    # Genuine evidence of free space would need a calibrated height slice.
    return distance, math.degrees(angle), votes(tight_masks), votes(wide_masks), votes(foreground_masks), True


def central_colour(rgb, centre, calibration):
    # A fixed-height patch on the existing projection, as a controlled
    # ablation. This is not a reproduction of the production colour classifier.
    horizontal = centre[None,:] + [[0.,0.]]
    pixels = projected_columns(horizontal, np.linspace(.047,.073,7), calibration)
    pixels = pixels + np.array([-2.,0.,2.])[None,:,None]*np.array([1.,0.])
    scores, valid = sample_colours(rgb, pixels, calibration['image_support'])
    if valid.mean() < .8:
        return None
    r,g = np.median(scores[valid],axis=0)
    return 'red' if r>.12 and r-g>.06 else 'green' if g>.12 and g-r>.06 else None


def square_outline(rgb, calibration, centre, yaw):
    answer = estimate(rgb, calibration, centre, yaw, maximum_range_m=1.75)
    if 'colour' in answer:
        return answer
    # Search lateral placement error within 25 mm so a slot centre is only
    # a prior. Multiple colours among successful hypotheses mean abstention.
    lateral = np.array([-centre[1],centre[0]])/np.linalg.norm(centre)
    answers = [estimate(rgb, calibration, centre+shift*lateral, yaw, maximum_range_m=1.75)
               for shift in (-.025,-.012,.012,.025)]
    qualified = [a for a in answers if 'colour' in a]
    if len({a['colour'] for a in qualified}) != 1:
        return answer
    strongest = max(qualified,key=lambda a:a['support_columns'])
    if len({a['class'] for a in qualified}) > 1:
        return {**strongest,'class':None}
    return strongest


def local_chroma(rgb, centre, yaw, calibration, *, trace=None):
    """Score distinguishable colour across a projected face against local flanks."""
    distance = np.linalg.norm(centre)
    if not .18 <= distance <= 1.75:
        return None
    bearing = math.atan2(centre[1],centre[0])
    half = math.atan2(.025,distance)
    angles = bearing + half*np.r_[np.linspace(-.52,.52,9), -1.95, 1.95]
    rays = np.column_stack((np.cos(angles),np.sin(angles)))
    ranges = near_face(rays[:9],centre,yaw)
    samples = rays*np.r_[ranges,np.median(ranges),np.median(ranges)][:,None]
    projected = projected_columns(samples,np.arange(.0175,.145,.0075),calibration)
    _, valid = sample_colours(rgb,projected,calibration['image_support'])
    pixels = cv2.remap(rgb,projected[...,0].astype('float32'),projected[...,1].astype('float32'),cv2.INTER_LINEAR)
    r,g,b = np.moveaxis(pixels.astype(float),-1,0)
    light = np.maximum(65.,np.max(pixels,axis=2))
    red = np.minimum(r-g,r-b)/light
    green = (g-r+.30*(b-r))/light
    usable = valid[:,:9] & valid[:,9:].all(axis=1)[:,None] & (g[:,:9] > 30)
    red_mask = (red[:,:9]>.12) & (red[:,:9]-np.maximum(0,red[:,9:].max(axis=1))[:,None]>.075)
    green_mask = ((green[:,:9]>.049) & (g[:,:9]-r[:,:9]>=3) & (g[:,:9]-b[:,:9] >= -23)
                  & (green[:,:9]-np.maximum(0,green[:,9:].max(axis=1))[:,None]>.038))
    if trace is not None:
        trace.update(pixels=projected, valid=valid, supported=np.stack((red_mask & usable, green_mask & usable), axis=2),
                     heights=np.arange(.0175,.145,.0075))
    qualified = []
    for name,mask in (('red',red_mask),('green',green_mask)):
        rows = np.count_nonzero(mask & usable,axis=1)>=5
        if np.any(rows[:-2] & rows[1:-1] & rows[2:]):
            qualified.append(name)
    return qualified[0] if len(qualified)==1 else None


def native_images(archive, sequences):
    """Read only the indexed rest frames and verify each record before decoding."""
    images = {}
    with tarfile.open(archive) as tar:
        for member in tar.getmembers():
            if not re.fullmatch(r'1-clean/onboard-camera/camera-\d+\.ctr',member.name):
                continue
            index = tar.extractfile(member.name+'.index.jsonl')
            with index, tar.extractfile(member) as binary:
                for line in index:
                    item = json.loads(line)
                    if item['seq'] not in sequences:
                        continue
                    if not 0 <= item['offset'] < item['offset']+item['bytes'] <= member.size:
                        raise ValueError('Native camera index exceeds chunk')
                    binary.seek(item['offset'])
                    frame, raw = next(read_records(binary))
                    metadata = frame['metadata']
                    if (frame['seq'] != item['seq'] or metadata['width'] != 1100
                            or metadata['height'] != 1100 or 'sYCC' not in metadata['color_space']):
                        raise ValueError('Unexpected native frame in the stationary window')
                    planes = planes_from_buffer(raw,1100,1100,metadata['stride'])
                    rgb = cv2.cvtColor(bgr_from_yuv420(planes),cv2.COLOR_BGR2RGB)
                    images[frame['seq']] = (rgb,planes)
    if images.keys() != sequences:
        raise ValueError('Native frames are missing from the selected replay')
    return images


def observation_data(run, hold):
    capture = json.loads((clip_directory(run)/f"{hold['section']}.json").read_bytes())
    start = (hold['rest_t']-capture['brake'])*1000
    end = (hold['rest_verified_through_t']-capture['brake'])*1000
    def in_window(frame):
        return start <= frame['t'] <= end
    return ([f['seq'] for f in capture['camera'] if in_window(f) and f['w']==1100],
            [np.frombuffer(base64.b64decode(f['pixels']),dtype=np.uint8).reshape(100,100)
             for f in capture['depth'] if in_window(f) and not f.get('estimated')],
            [np.frombuffer(base64.b64decode(f['points']),dtype='<i2').reshape(-1,2)*.001
             for f in capture['lidar'] if in_window(f)])


def combined_colour(*reads):
    values = {read for read in reads if read}
    return values.pop() if len(values)==1 else None
