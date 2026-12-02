"""Run the competition Open startup with simulated actuator outputs on the Pi."""

import argparse
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[2]


def runtime_command(output, baseline, recovery_spec=None, *, gyro_lidar_trial=False, otos_recovery_trial=False):
    speed = '1.00' if gyro_lidar_trial else '1.30'
    return [sys.executable, '-B', str(ROOT/'src/tests/perception_web_test.py'),
            '--race-mode', 'auto', '--navigation-direction', 'auto',
            '--competition-localization', 'v98', '--motion-process', '--navigation-fast-steering',
            '--independent-localization', '--native-map-clock', '--direct-lidar', '--navigation-otos-travel-fallback',
            '--free-race-lookahead-layout' if baseline else '--free-race-native-discovery',
            '--free-race-speed-mps', speed, '--drive-command-max-speed-mps', speed,
            *(['--lab-open-gyro-lidar', '--drivebase-current-forward-limit-mps', speed] if gyro_lidar_trial else []),
            *(['--lab-open-otos-recovery'] if otos_recovery_trial else []),
            '--drivebase-speed-controller', 'target-model', '--drive-control-rate', '100',
            '--no-drive-control', '--no-competition-start-gate', '--no-reset-tracking',
            '--no-web-portal', '--no-camera-color',
            *(['--lab-recovery-preflight', str(recovery_spec)] if recovery_spec else []),
            '--integration-native-capture', str(output/'acquisition.npz'),
            '--drive-debug-log', str(output/'drive.csv'), '--log-root', str(output/'robot')]


def evaluate(output, baseline, elapsed, *, transfer=False, gyro_lidar_trial=False, otos_recovery_trial=False):
    from competition_sensor_replay import CAPTURE_GAP_LIMIT_MS, load_capture, stats

    def read(name):
        return json.loads((output/name).read_text(encoding='utf-8'))

    estimator, motion, lidar = (read(name) for name in ('localization-owner.json', 'motion-owner.json', 'lidar-source.json'))
    accepted = [fit for fit in estimator.get('scan_results', ()) if fit.get('accepted')]
    discovery = estimator.get('native_open_discovery', {})
    with (output/'drive_commands.csv').open(encoding='utf-8', newline='') as handle:
        rows = list(csv.DictReader(handle))
    map_ages = [1000*float(row['steering_tracking_map_age_s']) for row in rows
                if row.get('steering_tracking_map_age_s')]
    leases = [float(row['mission_lease_remaining_ms']) for row in rows if row.get('mission_lease_remaining_ms')]
    source = lidar.get('scan_arrival_gap_ms', {})
    try:
        streams, recorder_drops = load_capture(output)
        recording = {key: dict(frames=len(frames), interval_ms=stats(
                        [1000*(b['received_t']-a['received_t']) for a, b in zip(frames, frames[1:])]))
                     for key, frames in streams.items()}
        recording['writer_drops'] = recorder_drops
        recording['motion_sensor_drops'] = motion.get('sensor_drops')
    except (OSError, ValueError, KeyError) as error:
        recording = dict(error=str(error))
    result = dict(baseline=baseline, runtime_s=elapsed, simulated_outputs=motion.get('simulated_outputs'),
                  accepted_scans=len(accepted), scan_arrival_gap_ms=source,
                  max_steering_map_age_ms=max(map_ages, default=None),
                  minimum_watchdog_lease_ms=min(leases, default=None), discovery=discovery, raw_capture=recording,
                  planar_filter_backend=estimator.get('planar_filter_backend'))
    if transfer:
        result['transfer_preflight'] = True
    if discovery.get('elapsed_s', 0) > 0:
        result['discovery_cpu_core'] = discovery['total_cpu_s']/discovery['elapsed_s']
    if not result['simulated_outputs'] or len(accepted) < 30 or motion.get('shutdown_error') or estimator.get('error'):
        result['failure'] = 'The simulated motion owner or accepted LiDAR stream did not qualify'
    if baseline and not any(scan.get('open_layout_votes') for scan in accepted):
        result['failure'] = 'The baseline did not classify an autonomous Open start'
    if not baseline and (not discovery.get('ready') or discovery.get('worker_error')
                         or discovery.get('exitcode') != 0 or discovery.get('analyzed', 0) < 30):
        result['failure'] = 'The native worker did not qualify an autonomous Open start and process fresh fits'
    if (recording.get('error') or recording.get('writer_drops') or recording.get('motion_sensor_drops') != 0
            or any(recording[key]['interval_ms'].get('max', float('inf')) > limit
                   for key, limit in CAPTURE_GAP_LIMIT_MS.items())):
        result['failure'] = 'The native acquisition recording did not pass the integrity check'
    if gyro_lidar_trial:
        from curve_translation_quality import GYRO_LIDAR_TRIAL_MAP_AGE_S
        events = estimator.get('translation_quality_events', ())
        modes = estimator.get('localization_mode_events', ())
        result['gyro_lidar_trial'] = dict(translation_quality_events=events, modes=[row['mode'] for row in modes])
        if not (events and modes and modes[-1]['mode'] == 'gyro_lidar'
                and all(row.get('gyro_retained') and row.get('translation_used') is False
                        and row.get('bridge_received_age_limit_s') == GYRO_LIDAR_TRIAL_MAP_AGE_S for row in events)):
            result['failure'] = 'The gyro/LiDAR trial did not verify disabled OTOS translation and the 165 ms bridge'
    if otos_recovery_trial:
        from curve_translation_quality import GYRO_LIDAR_TRIAL_MAP_AGE_S
        profile = estimator.get('otos_recovery_trial')
        modes = [row['mode'] for row in estimator.get('localization_mode_events', ())]
        result['otos_recovery_trial'] = dict(profile=profile, modes=modes)
        if (profile != dict(adaptive_recovery=True, bridge_received_age_limit_s=GYRO_LIDAR_TRIAL_MAP_AGE_S)
                or not modes or modes[-1] != 'otos_gyro_lidar'):
            result['failure'] = 'The stationary stack did not verify active OTOS translation and qualified recovery'
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--baseline', action='store_true', help='Use the existing Open detector at identical sensor settings')
    trial = parser.add_mutually_exclusive_group()
    trial.add_argument('--gyro-lidar-test', action='store_true', help='Withhold OTOS translation in the stationary stack')
    trial.add_argument('--otos-recovery-test', action='store_true', help='Check the sample-based OTOS recovery profile')
    parser.add_argument('--transfer-preflight', type=Path, metavar='CAMPAIGN',
                        help='Check the motor-inhibited recovery localization from an archived stop')
    parser.add_argument('--seconds', type=int, choices=range(20, 61), default=32, metavar='20–60')
    args = parser.parse_args()
    if args.baseline and (args.gyro_lidar_test or args.otos_recovery_test):
        parser.error('Localization trials use the native Open stack')
    if not sys.platform.startswith('linux'):
        parser.error('This stationary sensor test runs on the Pi')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    environment = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', CARLTRON_FAST_MAP_RESULTS='1',
                       PYTHONUNBUFFERED='1')
    began = time.monotonic()
    with (output/'console.log').open('xb') as console:
        process = subprocess.Popen(runtime_command(output, args.baseline, args.transfer_preflight,
                                   gyro_lidar_trial=args.gyro_lidar_test,
                                   otos_recovery_trial=args.otos_recovery_test), cwd=ROOT, env=environment,
                                   stdout=console, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            process.wait(args.seconds)
        except (subprocess.TimeoutExpired, KeyboardInterrupt):
            process.send_signal(signal.SIGINT)
            try:
                process.wait(12.)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
                raise RuntimeError(f'Stationary runtime did not shut down cleanly. See {output / "console.log"}.')
    if process.returncode:
        raise RuntimeError(f'Stationary runtime exited with {process.returncode}. See {output / "console.log"}.')
    result = evaluate(output, args.baseline, time.monotonic()-began, transfer=bool(args.transfer_preflight),
                      gyro_lidar_trial=args.gyro_lidar_test, otos_recovery_trial=args.otos_recovery_test)
    if environment.get('CARLTRON_NATIVE_PLANAR_FILTER') and result['planar_filter_backend'] != 'native':
        result['failure'] = 'The packaged native planar filter did not start'
    (output/'summary.json').write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(result, indent=2))
    return int('failure' in result)


if __name__ == '__main__':
    raise SystemExit(main())
