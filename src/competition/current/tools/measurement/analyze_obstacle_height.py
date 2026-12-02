"""Reconstruct registered SEN0581 height and check what a LiDAR miss means in recorded holds."""

import argparse
import json
import math
from pathlib import Path
import re
import tarfile

import numpy as np

from score_obstacle_holds import (
    ARCHIVES, LENS, TRUTH, clip_directory, local_chroma, observation_data, read_inputs, slots,
)
from score_obstacle_coverage import recorded_poses
from native_colour import bgr_from_yuv420, planes_from_buffer
from observation_replay.export import camera_clock
from session import read_records
from sign_height_observation import ErrorBudget, estimate
import cv2


LENS_HEIGHT = .018
SENSOR_YAW = math.radians(-29)
SENSOR_OFFSET = np.array([.1741, -.02275])
LIDAR_OFFSET = np.array([.0975, 0.])
PIXEL = np.arange(100)
FX = 50 / math.tan(math.radians(35))
FY = 50 / math.tan(math.radians(30))
U, V = np.meshgrid((49.5 - PIXEL) / FX, (49.5 - PIXEL) / FY)
NORMALIZER = np.sqrt(1 + U**2 + V**2)


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, s], [-s, c]])


def decode(codes, *, axial):
    depth = (codes.astype(float) / 5.1)**2 / 1000
    return depth if axial else depth / NORMALIZER


def fit_floor(frames, turn, *, axial, free_height=False):
    codes = np.median(np.rot90(frames, turn, axes=(1, 2)), axis=0)
    depth = decode(codes, axial=axial)
    mask = (PIXEL[:, None] >= 53) & (PIXEL[:, None] <= 59) & (depth > .15) & (depth < .90)
    if mask.sum() < 50:
        return None
    z = depth[mask]
    if free_height:
        predictors = np.column_stack((np.ones_like(z), U[mask], -1/z))
        observed = V[mask]
        coefficients = np.array([np.median(V[mask] + LENS_HEIGHT/z), 0., LENS_HEIGHT])
    else:
        predictors = np.column_stack((np.ones_like(z), U[mask]))
        observed = V[mask] + LENS_HEIGHT / z
        coefficients = np.array([np.median(observed), 0.])
    for _ in range(4):
        residual = np.abs(observed - predictors @ coefficients)
        selected = residual <= np.quantile(residual, .68)
        coefficients = np.linalg.lstsq(predictors[selected], observed[selected], rcond=None)[0]
    residual = np.abs(observed - predictors @ coefficients) * z
    return dict(coefficients=coefficients.tolist(), horizon_row=float(49.5 - coefficients[0] * FY),
                effective_roll_deg=math.degrees(math.atan(coefficients[1])),
                lens_height_mm=1000*float(coefficients[2]) if free_height else LENS_HEIGHT*1000,
                median_abs_error_mm=float(np.median(residual) * 1000), samples=int(mask.sum()))


def through_square(origin, directions, centre, half_width):
    with np.errstate(divide='ignore', invalid='ignore'):
        boundaries = (centre + np.array([[-half_width], [half_width]]) - origin) / directions[:, None, :]
    parallel = abs(directions) < 1e-10
    entry = np.where(parallel, -np.inf, np.min(boundaries, axis=1)).max(axis=1)
    exit_ = np.where(parallel, np.inf, np.max(boundaries, axis=1)).min(axis=1)
    outside = (parallel & (abs(origin - centre) > half_width)).any(axis=1)
    valid = ~outside & (entry > 0) & (exit_ > entry)
    return valid, entry, exit_


def lidar_slot_vote(points, pose, centre):
    """A clearing ray must cross the slot and hit farther away."""
    xy, yaw = pose
    transform = rotation(yaw)
    origin = xy + LIDAR_OFFSET @ transform
    xy_points = xy + points @ transform
    delta = xy_points - origin
    ranges = np.linalg.norm(delta, axis=1)
    usable = ranges > .05
    valid, near, far = through_square(origin, delta[usable] / ranges[usable, None], centre, .025)
    measured = ranges[usable]
    behind = valid & (measured > far + .075)
    foreground = valid & (measured < near - .040)
    nearby = int((np.linalg.norm(xy_points - centre, axis=1) < .070).sum())
    hits = int((valid & (measured >= near - .030) & (measured <= far + .030)).sum())
    if hits >= 3:
        action = 'occupied_plane'
    elif nearby == 0 and behind.sum() >= 2 and not foreground.any():
        action = 'clear_plane'
    else:
        action = 'unknown'
    return dict(action=action, slot_hits=hits, nearby_points=nearby, rays_behind=int(behind.sum()),
                nearer_rays=int(foreground.sum()))


def target_read(frames, pose, centre, floor, *, axial, early_bias,
                sensor_offset=SENSOR_OFFSET, sensor_yaw=SENSOR_YAW, turn=1, minimum_frames=3, trace=None):
    xy, yaw = pose
    origin = xy + sensor_offset @ rotation(yaw)
    lens_yaw = yaw + sensor_yaw
    directions = np.column_stack((np.ones(100), U[0])) @ rotation(lens_yaw)
    visible, near, far = through_square(origin, directions, centre, .038)
    if trace is not None:
        trace["columns"] = visible
    if not visible.any():
        return None
    codes = np.rot90(frames, turn, axes=(1, 2))
    depth = decode(codes, axial=axial)
    intercept, slope = floor['coefficients']
    height = LENS_HEIGHT + depth * (V - intercept - slope * U)
    masks = ((codes > 0) & (codes < 255) & visible & (depth >= near - early_bias)
             & (depth <= far + .065) & (height >= .008) & (height <= .235))
    consistent = masks.sum(axis=0) >= max(minimum_frames, math.ceil(len(frames)*.6))
    if trace is not None:
        trace["candidates"] = consistent
    count, labels, stats, _ = cv2.connectedComponentsWithStats(consistent.astype(np.uint8))
    candidates = [i for i in range(1, count) if stats[i, cv2.CC_STAT_WIDTH] >= 2
                  and stats[i, cv2.CC_STAT_HEIGHT] >= 2 and stats[i, cv2.CC_STAT_AREA] >= 4]
    if not candidates:
        return None
    chosen = max(candidates, key=lambda i: stats[i, cv2.CC_STAT_AREA])
    component = labels == chosen
    supported_rows = np.flatnonzero(component.sum(axis=1) >= 2)
    if not len(supported_rows):
        return None
    row = int(supported_rows[0])
    columns = np.flatnonzero(component[row])
    if trace is not None:
        trace.update(component=component, top_row=row, top_columns=columns)
    samples = masks[:, row, columns]
    reported_top = float(np.median(height[:, row, columns][samples]))
    axis_top = float(np.median(depth[:, row, columns][samples]))
    relative_x, relative_y = (centre - origin) @ rotation(-lens_yaw)
    bearing = math.atan2(relative_y, relative_x)
    # Rows give a second estimate using the known slot range. This is less
    # sensitive to a range bias, but still needs a clear upper edge.
    projected_top = float(LENS_HEIGHT + relative_x * np.median(V[row, columns] - intercept - slope*U[row, columns]))
    head_codes = codes[:, max(0, row-3):row, :][:, :, columns]
    valid_head = (head_codes > 0) & (head_codes < 255)
    head_depth = depth[:, max(0, row-3):row, :][:, :, columns]
    above = float(np.mean(valid_head & (head_depth > far[columns] + .075))) if row else 0.
    points_per_frame = np.count_nonzero(masks & component, axis=(1,2))
    return dict(top_row=row, first_column=int(columns.min()), last_column=int(columns.max()),
                centre_col=float(49.5 - FX*math.tan(bearing)), top_mm=reported_top*1000,
                projected_row_top_mm=projected_top*1000, expected_axial_m=float(relative_x),
                measured_axial_m=axis_top, visible_behind_above=above,
                qualifying_frames=int((points_per_frame >= 4).sum()),
                frames=len(frames), component_pixels=int(component.sum()))


def moving_depth_frames(clip, end_s):
    for frame in clip['depth']:
        t = clip['brake'] + frame['t']/1000
        if end_s < t and not frame['estimated']:
            yield t


def pose_at(poses, t):
    p = np.asarray(poses)
    unwrapped = np.unwrap(np.deg2rad(p[:, 3]))
    return np.array([np.interp(t, p[:, 0], p[:, i]) for i in (1, 2)]), np.interp(t, p[:, 0], unwrapped)


def approach(clip, poses, centre):
    """Check logged range and data availability, without claiming a live lane feasibility result."""
    release = clip['release']
    frames = list(moving_depth_frames(clip, release))
    samples = []
    for t in frames:
        pose = pose_at(poses, t)
        lens = pose[0] + SENSOR_OFFSET @ rotation(pose[1])
        forward, left = (centre - lens) @ rotation(-pose[1] - SENSOR_YAW)
        speed = min(clip['drive'], key=lambda p: abs(t-clip['brake']-p['t']/1000))['speed']
        samples.append(dict(after_release_ms=(t-release)*1000, range_m=float(np.linalg.norm(centre-lens)),
                            bearing_deg=math.degrees(math.atan2(left,forward)), speed_mps=speed))
    gate = gate_crossing(poses, release, centre[1])
    first_gate = gate_crossing(poses, release, .50)
    return dict(release_s=release, elapsed_to_axle_gate_s=gate-release if gate is not None else None,
                elapsed_to_first_axle_gate_s=first_gate-release if first_gate is not None else None,
                last_recorded_frame=samples[-1] if samples else None, frames_after_release=len(samples),
                samples=samples)


def gate_crossing(poses, release, gate_y):
    return next((t for t, _, y, _ in poses if t > release and y <= gate_y), None)


def rgb_approach(archive, poses, centre, start, stop, calibration):
    scans = []
    with tarfile.open(archive) as source:
        clock, _ = camera_clock(source)
        if clock is None:
            return scans
        for member in source.getmembers():
            if not re.fullmatch(r'1-clean/onboard-camera/camera-\d+\.ctr', member.name):
                continue
            with source.extractfile(member.name+'.index.jsonl') as index, source.extractfile(member) as binary:
                for item in map(json.loads, index):
                    if not start-.5 <= item['available_ns']/1e9 <= stop+.5:
                        continue
                    binary.seek(item['offset'])
                    frame, payload = next(read_records(binary))
                    stamp = (frame['source_ns']-clock)/1e9
                    if not start <= stamp <= stop:
                        continue
                    metadata = frame['metadata']
                    width = metadata['width']
                    controls = metadata['control_metadata']
                    if (width not in (512,1100) or metadata['height'] != width
                            or controls.get('ScalerCrop', {}).get('repr') != '(408, 0)/2464x2464'
                            or not metadata['image_parameters_usable'] or 'sYCC' not in metadata['color_space']):
                        continue
                    planes = planes_from_buffer(payload, width, width, metadata['stride'])
                    rgb = cv2.cvtColor(bgr_from_yuv420(planes), cv2.COLOR_BGR2RGB)
                    if width < 1100:
                        rgb = cv2.resize(rgb, (1100,1100), interpolation=cv2.INTER_LINEAR)
                    position, yaw = pose_at(poses, stamp)
                    lens_offset = .19822 - .10072 + calibration['parameters'][7]
                    local = (centre-position) @ rotation(-yaw) - [lens_offset, 0.]
                    colour = local_chroma(rgb, local, -yaw, calibration)
                    height = estimate(rgb, calibration, local, -yaw,
                                      budget=ErrorBudget(pixels=3*1100/width), maximum_range_m=1.75)
                    scans.append(dict(after_release_ms=(stamp-start)*1000, range_m=float(np.linalg.norm(local)),
                                      width=width, exposure_ms=controls.get('ExposureTime',0)/1000,
                                      colour=colour, outline_colour=height.get('colour'),
                                      top_mm=1000*height['height_m'] if 'height_m' in height else None,
                                      interval_mm=[1000*x for x in height.get('interval_m',[])],
                                      height_class=height.get('class')))
    return sorted(scans, key=lambda x: x['after_release_ms'])


def run(output):
    rows, floors, approaches = [], [], []
    archive_poses = {}
    calibration = json.loads(LENS.read_text(encoding='utf-8'))
    for run_id, hold in read_inputs():
        section = hold['section']
        clip = json.loads((clip_directory(run_id)/f'{section}.json').read_bytes())
        unit_confirmed = bool(clip['depthUnitConfirmed'])
        _, frames, lidar = observation_data(run_id, hold)
        frames = np.stack(frames)
        models = {f'{turn}_{mode}': fit_floor(frames, turn, axial=mode=='axial')
                  for turn in range(4) for mode in ('axial', 'radial')}
        models['1_axial_free_height'] = fit_floor(frames, 1, axial=True, free_height=True)
        floors.append(dict(run=run_id, section=section, unit_confirmed=unit_confirmed, models=models))
        pose = np.array([hold['rear_axle_x_m'],hold['rear_axle_y_m']]), math.radians(hold['heading_deg'])
        for slot, centre in slots(section):
            votes = [lidar_slot_vote(points, pose, centre) for points in lidar]
            axial = target_read(frames, pose, centre, models['1_axial'], axial=True, early_bias=.14)
            radial = target_read(frames, pose, centre, models['1_radial'], axial=False, early_bias=.14)
            strict = target_read(frames, pose, centre, models['1_axial'], axial=True, early_bias=.065)
            label = TRUTH[section].get(slot)
            rows.append(dict(run=run_id, section=section, slot=slot, label=label, unit_confirmed=unit_confirmed, axial=axial,
                             radial=radial, strict=strict, lidar=votes))
            if label and label[0] == 'F':
                if run_id not in archive_poses:
                    archive_poses[run_id] = recorded_poses(ARCHIVES[run_id])
                poses = archive_poses[run_id]
                motion = approach(clip, poses, centre)
                stop = motion['release_s'] + motion['elapsed_to_axle_gate_s']
                rgb = rgb_approach(ARCHIVES[run_id], poses, centre, motion['release_s'], stop, calibration)
                approaches.append(dict(run=run_id, rgb_after_release=rgb, **motion))
    colour_rows = json.loads((output.parent/'physical-holds.json').read_bytes())
    colours = {(row['run'], row['slot']): row['rgb_local_chroma'] for row in colour_rows}
    short_candidates = []
    for row in rows:
        clear = sum(v['action']=='clear_plane' for v in row['lidar'])
        if row['strict'] and colours[row['run'], row['slot']] and clear >= max(3, math.ceil(len(row['lidar'])*.6)):
            short_candidates.append({key: row[key] for key in ('run', 'slot', 'label', 'unit_confirmed')})
    results = dict(floors=floors, slots=rows, approaches=approaches, shadow_short_candidates=short_candidates)
    output.write_text(json.dumps(results, indent=2, allow_nan=False), encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    run(parser.parse_args().output)

