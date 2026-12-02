"""Fit and check the Obstacle depth floor priors and fisheye image alignment."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
import stat
import sys
import threading
import time

import numpy as np


PROFILE = Path('tools/measurement/profiles/competition-obstacle-camera.json')
SIDES = ('left', 'right')
MODULES = ('tools/localization', 'tools/depth_bench', 'tools/measurement',
           'tools/measurement/obstacle_bench')
FLOOR_ROWS = slice(53, 60)
FY = 50 / np.tan(np.deg2rad(30))
U, V = np.meshgrid((49.5 - np.arange(100)) / (50 / np.tan(np.deg2rad(35))),
                   (49.5 - np.arange(100)) / FY)
DEPTH_MEDIAN_LIMIT_MM = 4.5
DEPTH_P90_LIMIT_MM = 12.0
RGB_CHECK_RMS_LIMIT_PX = 3.0
RGB_CHECK_MAX_LIMIT_PX = 6.0
RGB_COLUMNS = ('forward_m', 'left_m', 'height_m', 'column_px', 'row_px')
DEPTH_HEIGHT_MM = 18.


def sha(path):
    with path.open('rb') as worker:
        return hashlib.file_digest(worker, 'sha256').hexdigest()


def load_package(root):
    manifest_path = root / 'combined-manifest.json'
    manifest = json.loads(manifest_path.read_bytes())
    files = manifest['files']
    for path in (PROFILE.as_posix(), 'tools/localization/optics.py', 'tools/depth_bench/sen0581.py',
                 'tools/measurement/obstacle_bench/capture_pi.py', 'tools/measurement/safety.py'):
        if sha(root / path) != files.get(path):
            raise ValueError(f'Use a fresh extraction. Archived input differs: {path}')
    sys.path[:0] = [str(root / name) for name in MODULES]
    return manifest_path


def floor_samples(frames, turn):
    """Use clear-mat axial range samples below the expected horizon."""
    median = np.median(np.rot90(frames, turn, axes=(1, 2)), axis=0)[FLOOR_ROWS]
    depth = (median / 5.1) ** 2 / 1000
    support = (median > 0) & (median < 255) & (depth > .15) & (depth < .90)
    z, u, v = depth[support], U[FLOOR_ROWS][support], V[FLOOR_ROWS][support]
    if len(z) < 80 or np.ptp(u) < .60 or np.ptp(z) < .10:
        raise ValueError('Fewer than 80 floor samples or insufficient image and distance coverage')
    return z, np.column_stack((np.ones_like(u), u)), v


def fit_floor(frames, held_out, turn, height_mm):
    """Fit pitch and roll at the installed lens height. Check a second capture."""
    z, design, v = floor_samples(frames, turn)
    height = height_mm / 1000
    observed = v + height / z
    coefficients = np.array([np.median(observed), 0.])
    for _ in range(4):
        residual = np.abs(observed - design @ coefficients)
        used = residual <= np.quantile(residual, .68)
        coefficients = np.linalg.lstsq(design[used], observed[used], rcond=None)[0]
    residual = np.abs(observed - design @ coefficients) * z * 1000
    check_z, check_design, check_v = floor_samples(held_out, turn)
    check = np.abs(height + check_z * (check_v - check_design @ coefficients)) * 1000
    floor = dict(coefficients=coefficients.tolist(), horizon_row=float(49.5 - coefficients[0] * FY),
                 effective_roll_deg=float(np.rad2deg(np.arctan(coefficients[1]))), lens_height_mm=height_mm,
                 median_abs_error_mm=float(np.median(residual)), samples=len(z))
    qualification = dict(samples=len(check), median_mm=float(np.median(check)), p90_mm=float(np.quantile(check, .90)))
    qualification['pass'] = (qualification['median_mm'] <= DEPTH_MEDIAN_LIMIT_MM
                             and qualification['p90_mm'] <= DEPTH_P90_LIMIT_MM
                             and 42 <= floor['horizon_row'] <= 54 and abs(floor['effective_roll_deg']) <= 3.)
    return floor, qualification


def read_marks(path):
    with path.open(newline='', encoding='utf-8-sig') as worker:
        rows = list(csv.DictReader(worker))
    groups = {row['group'].strip() for row in rows}
    values = np.array([[float(row[key]) for key in RGB_COLUMNS] for row in rows])
    if (len(rows) < 6 or len(groups) < 2 or '' in groups or not np.isfinite(values).all()
            or not ((values[:, 3:] >= 0) & (values[:, 3:] < 1100)).all()):
        raise ValueError('Each RGB set needs at least six finite marks from two labelled placements in the 1100 px crop')
    return groups, values


def fit_rgb(lens, training, held_out, project):
    """Estimate one shared radius shift and two image offsets with frozen lens intrinsics."""
    train_groups, train = training
    check_groups, check = held_out
    if train_groups & check_groups:
        raise ValueError('RGB fitting and check placements must have different group IDs')
    if set(map(tuple, train.tolist())) & set(map(tuple, check.tolist())):
        raise ValueError('RGB fitting and check sets share identical marks')
    baseline = np.asarray(lens['parameters'], dtype=float)
    model = lens['model']

    def rays(data):
        point = data[:, :3] - [0., 0., lens['fixed_height_m']]
        predicted = project(point, baseline, model)
        radial = predicted - baseline[:2]
        radius = np.linalg.norm(radial, axis=1)
        if np.any((radius < 390) | (radius > 550)):
            raise ValueError('RGB marks must project into the calibrated annular region, 390 to 550 px')
        axis = radial / radius[:, None]
        return point, axis

    point, axis = rays(train)
    check_point, check_axis = rays(check)
    design = np.column_stack((np.ones(len(axis)), axis))
    offset = np.sum((train[:, 3:] - project(point, baseline, model)) * axis, axis=1)
    correction, _, rank, singular = np.linalg.lstsq(design, offset, rcond=None)
    if rank != 3 or singular[0] / singular[-1] > 6:
        raise ValueError('RGB marks are concentrated in one direction. Use placements on different sides of the camera')
    updated = baseline.copy()
    updated[[8, 0, 1]] += correction
    error = check[:, 3:] - project(check_point, updated, model)
    radial_error = np.sum(error * check_axis, axis=1)
    tangent_error = np.sum(error * np.column_stack((-check_axis[:, 1], check_axis[:, 0])), axis=1)
    summary = dict(marks=len(check), radial_rms_px=float(np.sqrt(np.mean(radial_error ** 2))),
                   radial_max_px=float(np.max(abs(radial_error))), tangential_max_px=float(np.max(abs(tangent_error))))
    summary['pass'] = (summary['radial_rms_px'] <= RGB_CHECK_RMS_LIMIT_PX
                       and summary['radial_max_px'] <= RGB_CHECK_MAX_LIMIT_PX
                       and summary['tangential_max_px'] <= RGB_CHECK_MAX_LIMIT_PX
                       and float(np.max(abs(correction))) <= 12.)
    return updated.tolist(), dict(zip(('constant', 'x', 'y'), map(float, correction))), summary


def read_depth(path):
    with np.load(path, allow_pickle=False) as data:
        frames = {side: data[side] for side in SIDES}
    if any(f.dtype != np.uint8 or f.ndim != 3 or f.shape[1:] != (100, 100) or len(f) < 12
           for f in frames.values()):
        raise ValueError('Each raw UNIT=0 depth stream needs at least 12 uint8 100 by 100 frames')
    return frames


def fit(args, manifest):
    from optics import project

    calibration_path = args.package / PROFILE
    calibration = json.loads(calibration_path.read_bytes())
    captures = (args.depth_fit, args.depth_check, args.rgb_fit, args.rgb_check)
    depth_fit, depth_check, rgb_fit, rgb_check = captures
    digests = {key: sha(path) for key, path in zip(('depth_fit', 'depth_check', 'rgb_fit', 'rgb_check'), captures)}
    if digests['depth_fit'] == digests['depth_check'] or digests['rgb_fit'] == digests['rgb_check']:
        raise ValueError('Use separate fitting and check captures')
    floor_fit, floor_check = read_depth(depth_fit), read_depth(depth_check)
    depth = {}
    for side in SIDES:
        if np.array_equal(floor_fit[side], floor_check[side]):
            raise ValueError(f'Use a separate check capture for the {side} depth sensor')
        turn = calibration['floors'][side][0]
        floor, summary = fit_floor(floor_fit[side], floor_check[side], turn, DEPTH_HEIGHT_MM)
        calibration['floors'][side] = [turn, floor]
        depth[side] = dict(rotation_quarter_turns=turn, fit=floor, check=summary)
    lens = calibration['lens']
    alignment = calibration['rgb_alignment']
    for index, name in ((8, 'constant'), (0, 'x'), (1, 'y')):
        lens['parameters'][index] -= alignment[name]
    parameters, correction, rgb = fit_rgb(lens, read_marks(rgb_fit), read_marks(rgb_check), project)
    lens['parameters'] = parameters
    calibration['rgb_alignment'] = correction
    qualified = rgb['pass'] and all(row['check']['pass'] for row in depth.values())
    report = dict(qualified=qualified, inputs_sha256=digests,
                  package_manifest_sha256=sha(manifest), reference_profile_sha256=sha(calibration_path),
                  depth=depth, rgb=rgb, rgb_correction_px=correction)
    if args.report.exists() or args.output.exists() or args.report.resolve() == args.output.resolve():
        raise ValueError('Choose distinct new paths for the report and profile')
    if args.output.resolve().is_relative_to(args.package.resolve()):
        raise ValueError('Keep the output profile outside the archived package')
    if qualified:
        profile = (json.dumps(calibration, indent=2, allow_nan=False) + '\n').encode()
        with args.output.open('xb') as file:
            file.write(profile)
        report['new_profile_sha256'] = hashlib.sha256(profile).hexdigest()
    with args.report.open('x', encoding='utf-8') as file:
        file.write(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps({key: report[key] for key in ('qualified', 'depth', 'rgb', 'rgb_correction_px')}, indent=2))
    return 0 if qualified else 2


class DepthSink:
    def __init__(self):
        self.details = {}
        self.frames = []
        self.frame_ids = set()

    def write(self, stamp, payload, **meta):
        if len(self.frames) < 40 and meta['frame_id'] not in self.frame_ids:
            self.frame_ids.add(meta['frame_id'])
            self.frames.append(np.frombuffer(payload[0][20:-2], np.uint8).reshape(100, 100))


def capture(args):
    from capture_pi import depth
    from safety import install_guard, preflight

    if sys.platform != 'linux' or not args.actuators_disconnected:
        raise ValueError('Capture on the prepared Pi with the drive motor and steering servo disconnected')
    devices = [args.left_device.resolve(strict=True), args.right_device.resolve(strict=True)]
    info = [path.stat() for path in devices]
    if not all(stat.S_ISCHR(row.st_mode) for row in info) or info[0].st_rdev == info[1].st_rdev:
        raise ValueError('Select two distinct depth serial devices in left/right order')
    if args.output.exists():
        raise ValueError('Choose a new capture filename')
    install_guard()
    before = preflight()
    sinks, errors, stop = {side: DepthSink() for side in SIDES}, {}, threading.Event()

    def read(side, path):
        try:
            depth(sinks[side], stop, str(path), startup_pending=lambda: len(sinks[side].frames) < 40)
        except Exception as error:
            errors[side] = str(error)

    threads = [threading.Thread(target=read, args=item, daemon=True) for item in zip(SIDES, devices)]
    try:
        deadline = time.monotonic() + 10
        for thread in threads:
            thread.start()
        while not errors and min(len(sink.frames) for sink in sinks.values()) < 40 and time.monotonic() < deadline:
            time.sleep(.025)
    finally:
        stop.set()
        for thread in threads:
            if thread.ident is not None:
                thread.join(timeout=3)
    after = preflight()
    if before['pwm_before'] != after['pwm_before'] or errors or any(thread.is_alive() for thread in threads):
        raise ValueError(f'Capture failed or PWM state changed: {errors}')
    if any(len(sink.frames) < 40 or not sink.details['unit_confirmed'] for sink in sinks.values()):
        raise ValueError('Both depth streams must confirm UNIT=0 and return 40 frames')
    with args.output.open('xb') as file:
        np.savez_compressed(file, **{side: np.stack(sink.frames[4:]) for side, sink in sinks.items()})
    print(f'{args.output}: 36 raw frames per side')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--package', required=True, type=lambda s: Path(s).resolve(), help='Fresh Candidate 55 extraction')
    command = parser.add_subparsers(dest='command', required=True)
    fit_args = command.add_parser('fit')
    for name in ('depth-fit', 'depth-check', 'rgb-fit', 'rgb-check', 'report', 'output'):
        fit_args.add_argument('--' + name, required=True, type=Path)
    capture_args = command.add_parser('capture-depth')
    for name in ('left-device', 'right-device', 'output'):
        capture_args.add_argument('--' + name, required=True, type=Path)
    capture_args.add_argument('--actuators-disconnected', action='store_true')
    args = parser.parse_args()
    try:
        manifest = load_package(args.package)
        if args.command == 'fit':
            return fit(args, manifest)
        return capture(args)
    except (OSError, KeyError, ValueError, RuntimeError) as error:
        parser.exit(2, f'{error}\n')


if __name__ == '__main__':
    sys.exit(main())
