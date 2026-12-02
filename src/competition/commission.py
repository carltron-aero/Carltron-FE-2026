"""Validate or start the live-field profile for the packaged competition application."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
from unittest.mock import patch


ROOT = Path(__file__).resolve().parent
BASE = (
    '--race-mode', 'auto', '--navigation-direction', 'auto',
    '--drivebase-motor-profile', 'current-drive-brake', '--drivebase-speed-controller', 'target-model',
    '--drivebase-target-model-max-duty', '0.40', '--drive-control-rate', '100',
    '--drive-command-max-speed-mps', '0.90', '--navigation-obstacle-mode-max-speed-mps', '0.90',
    '--competition-localization', 'v98', '--motion-process', '--navigation-fast-steering',
    '--independent-localization', '--native-map-clock', '--direct-lidar',
)
# Both modes share calibration. Bench preview inhibits the outputs, and field
# mode hands authority to the physical start input.
PREVIEW = ('--no-drive-control', '--no-competition-start-gate', '--host', '127.0.0.1',
           '--web-debug', '--camera-web-debug')
FIELD = ('--official-run', '--enable-drive-control', '--deadman-source', 'physical')
ALIGNMENT = ('--race-mode', 'obstacle', '--no-camera-web-debug-mirror-angles')
OTOS_FIELDS = {
    'offset_x_m': '--otos-offset-x',
    'offset_y_m': '--otos-offset-y',
    'offset_h_deg': '--otos-offset-h',
    'linear_scalar': '--linear-scalar',
    'angular_scalar': '--angular-scalar',
}


def otos_calibration(path):
    payload = path.read_bytes()
    record = json.loads(payload)
    if not isinstance(record, dict) or record.get('reference') != 'rear_axle_midpoint':
        raise ValueError(f'{path.name} must use the rear_axle_midpoint reference')
    values = {}
    for key in OTOS_FIELDS:
        value = record.get(key)
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f'{path.name} needs a finite number for {key}')
        if key.endswith('_scalar') and value <= 0:
            raise ValueError(f'{path.name} needs a positive {key}')
        values[key] = value
    return values, hashlib.sha256(payload).hexdigest()


def profile(options):
    args = list(BASE)
    if options.primary_profile:
        values, digest = otos_calibration(options.primary_profile)
        for key, value in values.items():
            args.extend((OTOS_FIELDS[key], str(value)))
        # Identify the exact calibration bytes in the recorded run settings.
        args.extend(('--otos-mount-profile-id', f'sha256:{digest}'))
    if options.secondary_bus is not None:
        args.extend(('--secondary-otos-bus', str(options.secondary_bus)))
    if options.secondary_profile:
        otos_calibration(options.secondary_profile)
        args.extend(('--secondary-otos-profile', str(options.secondary_profile.resolve(strict=True))))
    if options.camera_bearing_offset_deg is not None:
        if not math.isfinite(options.camera_bearing_offset_deg):
            raise ValueError('The camera bearing offset must be finite')
        args.extend(('--camera-color-angle-offset-deg', str(options.camera_bearing_offset_deg)))
    return args


def sign_profile_identity(calibration_payload):
    return {
        'sign_source': 'onboard_depth_rgb_lidar',
        'calibration_sha256': hashlib.sha256(calibration_payload).hexdigest(),
        'source_manifests_sha256': {
            name: hashlib.sha256((ROOT / name).read_bytes().replace(b'\r\n', b'\n')).hexdigest()
            for name in ('source-manifest.json', 'dual-otos-manifest.json', 'live-signs-manifest.json')
        },
    }


def check(args, preview_flags):
    # Validate with the packaged Linux parser without probing devices or making a run log.
    sys.path.insert(0, str(ROOT / 'src/prod'))
    from robot_core import perception

    with patch.object(perception, '_configure_persistent_log_paths'), patch.object(sys, 'platform', 'linux'):
        parsed = {mode: perception.parse_args([*args, *flags])
                  for mode, flags in (('preview', preview_flags), ('field', FIELD))}
    preview, field = parsed['preview'], parsed['field']
    if (preview.enable_drive_control or not field.enable_drive_control or not field.competition_start_gate
            or field.deadman_source != 'physical' or field.race_mode != 'auto'
            or field.navigation_direction != 'auto' or field.lab_virtual_obstacles):
        raise SystemExit('The packaged parser did not preserve the preview and field start settings.')
    for mode, settings in parsed.items():
        print(json.dumps({
            'mode': mode, 'drive_enabled': settings.enable_drive_control,
            'start_source': settings.deadman_source, 'start_gate': settings.competition_start_gate,
            'race_mode': settings.race_mode, 'direction': settings.navigation_direction,
            'virtual_signs': settings.lab_virtual_obstacles, 'motion_process': settings.motion_process,
            'motor_profile': settings.drivebase_motor_profile,
            'speed_ceiling_mps': settings.drive_command_max_speed_mps,
            'target_model_duty_ceiling': settings.drivebase_target_model_max_duty,
            'primary_otos_profile': settings.otos_mount_profile_id,
            'primary_otos_offset_m_deg': [settings.otos_offset_x, settings.otos_offset_y, settings.otos_offset_h],
            'primary_otos_scalars': [settings.linear_scalar, settings.angular_scalar],
            'secondary_otos_bus': settings.secondary_otos_bus,
            'camera_bearing_offset_deg': settings.camera_color_angle_offset_deg,
        }))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('check', 'preview', 'field'))
    parser.add_argument('--primary-profile', type=Path)
    parser.add_argument('--secondary-bus', type=int)
    parser.add_argument('--secondary-profile', type=Path)
    parser.add_argument('--camera-alignment', action='store_true', help='show the unmirrored sector in the preview')
    parser.add_argument('--camera-bearing-offset-deg', type=float)
    parser.add_argument('--surprise-rule', action='store_true', help='use live height and colour decisions')
    parser.add_argument('--sign-calibration', type=Path, default=ROOT / 'sign-detector/calibration.json')
    parser.add_argument('--depth-left', type=Path)
    parser.add_argument('--depth-right', type=Path)
    options = parser.parse_args()
    if options.secondary_profile and options.secondary_bus is None:
        parser.error('--secondary-profile requires --secondary-bus')
    if options.camera_alignment and options.mode == 'field':
        parser.error('--camera-alignment is available only with check or preview')
    if options.surprise_rule and (options.depth_left is None or options.depth_right is None):
        parser.error('--surprise-rule requires --depth-left and --depth-right')
    if options.surprise_rule and options.depth_left == options.depth_right:
        parser.error('Left and right depth paths must identify distinct serial devices')
    if not options.surprise_rule and (options.depth_left is not None or options.depth_right is not None):
        parser.error('Depth device paths are used with --surprise-rule')
    if options.surprise_rule and options.camera_alignment:
        parser.error('Use a separate preview for legacy camera alignment')
    try:
        args = profile(options)
        if options.surprise_rule:
            sys.path.insert(0, str(ROOT / 'src/prod'))
            from robot_core.live_signs import LiveSignRuntime, load_calibration
            payload = options.sign_calibration.read_bytes()
            calibration = load_calibration(payload)
            identity = sign_profile_identity(payload)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    preview_flags = (*PREVIEW, *ALIGNMENT) if options.camera_alignment else PREVIEW
    if options.mode == 'check':
        check(args, preview_flags)
        if options.surprise_rule:
            print(json.dumps(identity))
        return
    if sys.platform != 'linux':
        parser.error('Use the prepared Raspberry Pi for a device run.')
    if options.mode == 'field' and (not sys.stdin.isatty() or os.getpgrp() != os.tcgetpgrp(sys.stdin.fileno())):
        parser.error('Start a field run from the foreground Pi terminal.')

    runner = ROOT / 'src/tests/perception_web_test.py'
    flags = preview_flags if options.mode == 'preview' else FIELD
    if options.surprise_rule:
        sys.path.insert(0, str(runner.parent))
        from perception_web_test import main as run_mission
        devices = {'left': options.depth_left, 'right': options.depth_right}
        with LiveSignRuntime(calibration, devices) as live_signs:
            return run_mission([*args, *flags], live_signs=live_signs, sign_profile_identity=identity)
    os.execv(sys.executable, [sys.executable, '-B', str(runner), *args, *flags])


if __name__ == '__main__':
    raise SystemExit(main())
