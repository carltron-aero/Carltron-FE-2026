"""Run the two supervised encoder-off field conditions from the parking bay."""

from contextlib import ExitStack
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from run_loaded_field import FIELD, ROLES, stop_worker, store


def interrupt(_signum, _frame):
    raise KeyboardInterrupt


def run_owner(mode, folder, reader):
    sys.path.insert(0, str(FIELD / 'tools/measurement'))
    from competition_integration_run import competition_args, stop_owner

    args = competition_args('', folder / 'robot', mode == 'run', '',
                            approach_mps=.90, speed_controller='target-model', virtual_layout='bay-green',
                            bay_start=True, fast_steering=True, otos_travel_fallback=True, actuation_hz=100.,
                            motion_process=True, independent_localization=True, native_map_clock=True, direct_lidar=True)
    for name in ('--integration-native-capture', '--external-optical-url', '--external-optical-key-file'):
        index = args.index(name)
        del args[index:index+2]
    args.remove('--web-debug')
    if '--no-competition-start-gate' in args:
        args.remove('--no-competition-start-gate')
    args += ['--lab-clean-field', '--no-web-portal', '--no-lidar-timing-debug', '--no-lidar-scan-debug-log',
             '--no-lidar-deskew-diagnostic-log', '--no-obstacle-slot-debug-log', '--no-camera-color-debug-log']
    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', PYTHONUNBUFFERED='1',
               CARLTRON_CONTROL_CPU='3', CARLTRON_SEPARATE_AUTHORITY='1', CARLTRON_AUTHORITY_DIRECT='1',
               CARLTRON_AUTHORITY_POLL='1', CARLTRON_AUTHORITY_NOTIFY='0', CARLTRON_AUTHORITY_PROBE='0',
               CARLTRON_FAST_MAP_RESULTS='1')
    placement = folder / 'placement'
    placement.mkdir()
    env['CARLTRON_TIMING_DIR'] = str(placement)
    for name in ('CARLTRON_OPTIMIZED_MAP', 'CARLTRON_OPTIMIZED_FILTER',
                 'CARLTRON_SUPERSEDE_STALE_SCANS'):
        env.pop(name, None)
    bindings = Path.home() / 'libcamera/build/src/py'
    if bindings.is_dir():
        env['PYTHONPATH'] = os.pathsep.join(filter(None, (str(bindings), env.get('PYTHONPATH'))))
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, interrupt)
    with (folder / 'console.log').open('xb') as console:
        command = [sys.executable, '-B', str(FIELD / 'src/tests/perception_web_test.py'), *args,
                   '--lab-terminal-control-fd', str(reader)]
        owner = subprocess.Popen(command, env=env, cwd=FIELD, stdout=console, stderr=subprocess.STDOUT,
                                 start_new_session=True, pass_fds=(reader,))
        os.close(reader)
        try:
            code = owner.wait(timeout=210.)
        finally:
            for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                signal.signal(signum, signal.SIG_IGN)
            stop_owner(owner)
    if code != 0:
        raise RuntimeError(f'Field controller exited {code}. See {folder / "console.log"}')
    receipt, = (folder / 'robot').glob('20*/clean-mission.json')
    result = json.loads(receipt.read_text())
    if not result['parked' if mode == 'run' else 'stationary_qualified']:
        raise RuntimeError(f'Attempt did not complete. See {folder}')
    store(folder / 'completion.json', result)


def attempt(mode, batch, name, loaded):
    folder = batch / name
    folder.mkdir()
    store(folder / 'settings.json', dict(added_workload=loaded, image_hz=37.5 if loaded else 0,
          dual_depth_hz=25 if loaded else 0, lap_ceiling_mps=.90, physical_outputs=mode == 'run',
          encoder=False, watchdog_ms=60, navigation_source='bay-green', onboard_perception=True,
          external_tracking=False, external_probes=False, camera_recording=False, raw_capture=False))
    print(f'{name}: {folder}', flush=True)
    work = folder / 'perception-load'
    workers = []
    with ExitStack() as resources:
        if loaded:
            work.mkdir()
            env = dict(os.environ, CARLTRON_BENCH_IMAGE='lookup', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
            for role in ROLES:
                log = resources.enter_context((work / f'{role}.log').open('xb'))
                worker = subprocess.Popen(['taskset', '-c', '0-2', sys.executable, '-B', str(FIELD/'run_loaded_field.py'),
                                           '--worker', role, '--output', str(work), '--scale', '1.25'],
                                          env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                workers.append(worker)
                resources.callback(stop_worker, worker)
            resources.callback((work / 'stop').touch)
            expires = time.monotonic()+20.
            while not all((work / f'{role}-ready.json').exists() for role in ROLES):
                if any(worker.poll() is not None for worker in workers) or time.monotonic() >= expires:
                    raise RuntimeError(f'Perception load failed to start. See {work}')
                time.sleep(.02)
            store(work / 'epoch.json', dict(monotonic_s=time.monotonic()+.15))
        unit = f'carltron-field-clean-{uuid.uuid4().hex[:8]}'
        reader, writer = os.pipe()
        scope = None
        try:
            scope = subprocess.Popen(['systemd-run','--user','--scope','--quiet','-p','Delegate=cpu',f'--unit={unit}',
                                      sys.executable,'-B',str(FIELD/'priority_scope.py'),'current','clean',unit,mode,
                                      str(folder),str(reader)], cwd=FIELD, start_new_session=True, pass_fds=(reader,))
            code = scope.wait(timeout=240.)
        finally:
            os.close(writer)
            os.close(reader)
            if scope is not None and scope.poll() is None:
                scope.send_signal(signal.SIGINT)
                scope.wait(timeout=38.)
    if code or not (folder/'completion.json').is_file():
        raise RuntimeError(f'{name} did not complete. See {folder}')
    if loaded and (any(worker.returncode for worker in workers)
                   or not all((work / f'{role}.json').is_file() for role in ROLES)):
        raise RuntimeError(f'{name} finished, but the added workload was incomplete. See {work}')
    print(f'{name} complete', flush=True)


def main(mode):
    if mode == 'run' and (not sys.stdin.isatty() or os.getpgrp() != os.tcgetpgrp(sys.stdin.fileno())):
        raise SystemExit('Start in the foreground Pi terminal.')
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, interrupt)
    batch = FIELD/'integration-runs'/f'clean-{time.strftime("%Y%m%dT%H%M%S")}-{uuid.uuid4().hex[:5]}'
    batch.mkdir(parents=True)
    try:
        if mode == 'stationary':
            attempt(mode, batch, 'stationary-loaded', True)
        else:
            print('Starting from the bay. Stay at the foreground terminal. Ctrl+C stops the batch.', flush=True)
            attempt(mode, batch, '1-clean', False)
            attempt(mode, batch, '2-clean-loaded', True)
    except KeyboardInterrupt:
        return 130
    return 0


if __name__ == '__main__':
    if len(sys.argv) == 5 and sys.argv[1] == '--owner' and sys.argv[2] in ('run', 'stationary'):
        try:
            run_owner(sys.argv[2], Path(sys.argv[3]), int(sys.argv[4]))
        except KeyboardInterrupt:
            sys.exit(130)
    elif len(sys.argv) == 2 and sys.argv[1] in ('run', 'stationary'):
        sys.exit(main(sys.argv[1]))
    else:
        raise SystemExit('Choose run or stationary.')
