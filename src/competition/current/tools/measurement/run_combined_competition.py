"""Launch one onboard-selected competition mission."""

import argparse
import json
import math
import os
from pathlib import Path
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[2]
PATHS = ('src/prod', 'src/tests', 'tools/measurement', 'tools/localization',
         'tools/measurement/obstacle_bench', 'tools/depth_bench')


def cap_qualification_speed(args, cap):
    """Apply the field test cap after the release profile has been selected."""
    for name in ('free_race_speed_mps', 'drive_command_max_speed_mps',
                 'drivebase_current_forward_limit_mps'):
        setattr(args, name, min(getattr(args, name), cap))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true', help='Verify the packaged profile without accessing hardware')
    mode.add_argument('--stationary', action='store_true', help='Use memory outputs throughout the run')
    parser.add_argument('--recordings', type=Path, default=Path('/home/carl/competition-runs'))
    parser.add_argument('--secondary-otos-bus', type=int)
    parser.add_argument('--secondary-otos-profile', type=Path)
    parser.add_argument('--require-fresh-start', action='store_true')
    parser.add_argument('--depth-left', type=Path)
    parser.add_argument('--depth-right', type=Path)
    parser.add_argument('--obstacle-calibration', type=Path,
                        default=ROOT / 'tools/measurement/profiles/competition-obstacle-camera.json')
    parser.add_argument('--obstacle-record-mib', type=int, default=0,
                        help='Bound the optional exact-input capture for Obstacle validation')
    parser.add_argument('--obstacle-fast-straights', action='store_true',
                        help='Trial 1.40 m/s straights and selected 1.30 m/s corners on Obstacle laps two and three')
    parser.add_argument('--obstacle-map-disagreement', action='store_true',
                        help='Trial a gyro/LiDAR handoff on sustained primary OTOS under-read')
    parser.add_argument('--obstacle-short-seat-rgb', action='store_true',
                        help='Trial the RGB background check for empty obstacle seats')
    parser.add_argument('--obstacle-floor-clearance', action='store_true',
                        help='Trial repeated measured floor inside plausible short sign footprints')
    parser.add_argument('--obstacle-volume-clearance', action='store_true',
                        help='Also use measured rays through plausible short sign volumes')
    parser.add_argument('--obstacle-rolling-observation', action='store_true',
                        help='Trial a stop-bounded moving observation for unresolved gates')
    parser.add_argument('--obstacle-rolling-preview', action='store_true',
                        help='Begin the rolling observation speed taper before the next corner')
    parser.add_argument('--qualification-speed-cap', type=float, metavar='MPS',
                        help='Cap the test run and close the recording after confirmed finish')
    options = parser.parse_args(argv)
    if options.obstacle_record_mib < 0:
        parser.error('Obstacle capture size must be nonnegative')
    cap = options.qualification_speed_cap
    if cap is not None and (not math.isfinite(cap) or not .95 <= cap <= 1.40):
        parser.error('The qualification speed cap must be in [0.95, 1.40] m/s')
    if options.secondary_otos_profile and options.secondary_otos_bus is None:
        parser.error('--secondary-otos-profile requires --secondary-otos-bus')
    depth_paths = (options.depth_left, options.depth_right)
    if any(depth_paths) and (not all(depth_paths) or depth_paths[0] == depth_paths[1]
                             or not all(path.is_absolute() for path in depth_paths)):
        parser.error('Supply two distinct absolute depth paths, or use the fitted car defaults')
    profile_flags = ['--require-fresh-start'] if options.require_fresh_start else []
    if options.secondary_otos_bus is not None:
        profile_flags.extend(('--secondary-otos-bus', str(options.secondary_otos_bus)))
    if options.secondary_otos_profile is not None:
        profile_flags.extend(('--secondary-otos-profile', str(options.secondary_otos_profile.resolve())))

    paths = [str(ROOT / path) for path in PATHS]
    sys.path[:0] = paths
    os.environ['PYTHONPATH'] = os.pathsep.join(paths + [os.environ.get('PYTHONPATH', '')])
    os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', CARLTRON_SURVEY_OTOS_POSITION_SPEED='0')
    from run_open_shakedown import open_runtime_environment, runtime_command
    runtime_env = open_runtime_environment(release_timing=True)
    runtime_env['CARLTRON_OBSTACLE_MAP_DISAGREEMENT'] = '1' if options.obstacle_map_disagreement else '0'
    floor_clearance = options.obstacle_floor_clearance or options.obstacle_volume_clearance
    short_seat_rgb = options.obstacle_short_seat_rgb or floor_clearance
    rolling_observation = options.obstacle_rolling_observation or options.obstacle_rolling_preview
    runtime_env['CARLTRON_OBSTACLE_SHORT_SEAT_RGB'] = '1' if short_seat_rgb else '0'
    runtime_env['CARLTRON_OBSTACLE_FLOOR_CLEARANCE'] = '1' if floor_clearance else '0'
    runtime_env['CARLTRON_OBSTACLE_VOLUME_CLEARANCE'] = '1' if options.obstacle_volume_clearance else '0'
    straight_trial = ['--obstacle-fast-straights'] if options.obstacle_fast_straights else []

    if options.check:
        from unittest.mock import patch
        from robot_core import perception

        command = runtime_command(Path('combined-check'), None, True, open_release_profile=True) + straight_trial + profile_flags
        with patch.object(perception, '_configure_persistent_log_paths'), patch.object(sys, 'platform', 'linux'):
            args = perception.parse_args(command[3:], combined_competition=True)
        if cap is not None:
            cap_qualification_speed(args, cap)
        from competition_obstacle_runtime import DETECTOR_MODE
        print(json.dumps(dict(profile='combined', mode=args.race_mode, direction=args.navigation_direction,
                              physical_start=args.deadman_source == 'physical', open_radius_m=args.free_race_layout_corner_radius_m,
                              fresh_press_required=args.require_fresh_start,
                              http_portal=args.web_portal,
                              open_speed_mps=args.free_race_speed_mps, native_discovery=args.free_race_native_discovery,
                              forward_command_limit_mps=args.drive_command_max_speed_mps,
                              drivetrain_forward_limit_mps=args.drivebase_current_forward_limit_mps,
                              stationary_imu_calibration=args.stationary_imu_calibration,
                              secondary_otos_bus=args.secondary_otos_bus,
                              secondary_otos_calibration=getattr(args, 'secondary_otos_calibration', None),
                              obstacle_fast_straights=args.obstacle_fast_straights,
                              obstacle_80_to_20_corner_cap_mps=args.navigation_corner_80_to_20_max_mps,
                              async_control_telemetry=runtime_env['CARLTRON_ASYNC_CONTROL_TELEMETRY'] == '1',
                              optimized_map=runtime_env['CARLTRON_OPTIMIZED_MAP'] == '1',
                              obstacle_map_disagreement=runtime_env.get('CARLTRON_OBSTACLE_MAP_DISAGREEMENT') == '1',
                              obstacle_short_seat_rgb=short_seat_rgb,
                              obstacle_floor_clearance=floor_clearance,
                              obstacle_volume_clearance=options.obstacle_volume_clearance,
                              obstacle_rolling_observation=rolling_observation,
                              obstacle_rolling_preview=options.obstacle_rolling_preview,
                              obstacle_processing=DETECTOR_MODE, hardware_accessed=False), indent=2))
        return 0

    if not sys.platform.startswith('linux'):
        parser.error('Live use requires the Pi ROS environment')
    os.environ.update(runtime_env)
    from competition_obstacle_runtime import CompetitionObstacleRuntime
    from perception_web_test import main as mission

    options.recordings.mkdir(parents=True, exist_ok=True)
    output = Path(tempfile.mkdtemp(prefix='combined-', dir=options.recordings)).resolve()
    command = runtime_command(output / 'pi', None, True, open_release_profile=True) + straight_trial + profile_flags
    print(f'Recording to {output}', flush=True)
    if cap is not None:
        print(f'Qualification speed cap {cap:.2f} m/s', flush=True)
    depth_devices = dict(zip(('left', 'right'), depth_paths)) if all(depth_paths) else None
    with CompetitionObstacleRuntime(output, options.obstacle_calibration,
                                    ROOT / 'obstacle-clearance-kernels.so', options.obstacle_record_mib * 2**20,
                                    rolling_observation=rolling_observation,
                                    rolling_preview=options.obstacle_rolling_preview,
                                    depth_devices=depth_devices) as obstacle:
        return mission(command[3:], obstacle_runtime=obstacle, inhibit_outputs=options.stationary,
                       qualification_speed_cap=cap)


if __name__ == '__main__':
    raise SystemExit(main())
