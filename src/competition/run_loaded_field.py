"""Run the encoder-off field launcher alongside recorded image and depth workloads."""
import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import uuid


WORK = Path(__file__).resolve().parent
FIELD = WORK
FIXTURES = Path('/home/carl/architecture-live-navigation-20261122/architecture-choice')
ROLES = ('image', 'depth')
MAX_DURATION = 420


def store(path, value):
    temporary = path.with_suffix('.partial')
    temporary.write_text(json.dumps(value, indent=2), encoding='utf-8')
    temporary.replace(path)


def worker(folder, role, scale):
    sys.path.insert(0, str(FIXTURES))
    from vision_load import cv2, depth_processor, image_processor

    cv2.setNumThreads(1)
    work, meta = image_processor() if role == 'image' else depth_processor()
    rate = (30 if role == 'image' else 20)*scale
    work(0)
    store(folder/f'{role}-ready.json', dict(pid=os.getpid(), rate=rate, input=meta,
                                           affinity=sorted(os.sched_getaffinity(0))))
    go, stop = folder/'epoch.json', folder/'stop'
    deadline = time.monotonic()+30
    while not go.exists() and not stop.exists() and time.monotonic() < deadline:
        time.sleep(.01)
    if stop.exists():
        return
    epoch = json.loads(go.read_text())['monotonic_s']
    samples = []
    for index in range(math.ceil(rate*MAX_DURATION)):
        release = epoch+index/rate
        time.sleep(max(0., release-time.monotonic()))
        if stop.exists():
            break
        start, cpu_start = time.monotonic(), time.process_time()
        components, extent = work(index)
        end = time.monotonic()
        samples.append([release, start, end, time.process_time()-cpu_start, components, extent])
    store(folder/f'{role}.json', dict(rate=rate, input=meta, epoch_s=epoch,
          columns=['release_s', 'start_s', 'completed_s', 'cpu_s', 'components', 'extent'],
          completed=len(samples), missed_deadlines=sum(end-release > 1/rate
          for release, _, end, *_ in samples), samples=samples))


def stop_worker(process):
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def supervise(mode, scale, timing_probes=False):
    if mode == 'run' and (not sys.stdin.isatty() or os.getpgrp() != os.tcgetpgrp(sys.stdin.fileno())):
        raise SystemExit('Start run in the foreground Pi terminal.')
    output = WORK/'captures'/f'{time.strftime("%Y%m%dT%H%M%S")}-{uuid.uuid4().hex[:5]}'
    output.mkdir(parents=True)
    runs = FIELD/'integration-runs'
    before = set(runs.iterdir())
    store(output/'load-manifest.json', dict(mode=mode, scale=scale, added_workload_only=True,
          image_hz=30*scale, paired_depth_hz=20*scale, workload_affinity=[0, 1, 2],
          navigation_source='bay-green preloaded layout', fixture_root=str(FIXTURES),
          launcher=str(FIELD/'run090.sh'), steering_rate_hz=100, lap_ceiling_mps=.90,
          encoder_acquisition=False, supervisor_status='/mission-status', field_timing_probes=timing_probes))
    tasks = []
    run_status = 1
    interrupted = None

    def receive(signum, _frame):
        nonlocal interrupted
        # The field launcher shares the original foreground process group.
        # It receives terminal Ctrl+C directly and owns the stop and cleanup.
        interrupted = signum

    monitored = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
    handlers = {signum: signal.signal(signum, receive) for signum in monitored}
    try:
        with ExitStack() as children:
            env = dict(os.environ, CARLTRON_BENCH_IMAGE='lookup', OPENBLAS_NUM_THREADS='1',
                       OMP_NUM_THREADS='1', PYTHONUNBUFFERED='1')
            for role in ROLES:
                log = children.enter_context((output/f'{role}.log').open('xb'))
                proc = subprocess.Popen(['taskset', '-c', '0-2', sys.executable, '-B', __file__,
                    '--worker', role, '--output', str(output), '--scale', str(scale)], env=env,
                    start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
                tasks.append(proc)
                children.callback(stop_worker, proc)
            children.callback((output/'stop').touch)
            ready = [output/f'{role}-ready.json' for role in ROLES]
            deadline = time.monotonic()+20
            while not all(report.exists() for report in ready):
                if interrupted:
                    return 128+interrupted
                if any(proc.poll() is not None for proc in tasks) or time.monotonic() >= deadline:
                    raise RuntimeError(f'Workload failed before arming. See {output}')
                time.sleep(.02)
            store(output/'epoch.json', dict(monotonic_s=time.monotonic()+.15))
            time.sleep(.22)
            if any(proc.poll() is not None for proc in tasks):
                raise RuntimeError(f'Workload stopped before arming. See {output}')
            print(f'Encoder off. Image load {30*scale:g} Hz and dual-depth {20*scale:g} Hz ready. Evidence {output}', flush=True)
            if mode == 'load-only':
                end = time.monotonic()+4
                while not interrupted and time.monotonic() < end:
                    time.sleep(.02)
                run_status = 0 if interrupted is None else 128+interrupted
            elif interrupted is None:
                field_env = dict(os.environ, CARLTRON_FIELD_OBSERVERS='1' if timing_probes else '0')
                field = subprocess.Popen(['bash', str(FIELD/'run090.sh'), mode], cwd=FIELD, env=field_env)
                forwarded = False
                while field.poll() is None:
                    if interrupted in (signal.SIGTERM, signal.SIGHUP) and not forwarded:
                        field.send_signal(interrupted)
                        forwarded = True
                    time.sleep(.10)
                run_status = field.returncode
            else:
                run_status = 128+interrupted
    finally:
        for signum, handler in handlers.items():
            signal.signal(signum, handler)

    reports = [output/f'{role}.json' for role in ROLES]
    workers_ok = len(tasks) == len(ROLES) and all(task.returncode == 0 for task in tasks) and all(path.is_file() for path in reports)
    store(output/'completion.json', dict(field_status=run_status, worker_status=[task.returncode for task in tasks],
                                         workload_complete=workers_ok, end_s=time.monotonic()))
    attempts = sorted(path for path in set(runs.iterdir())-before if path.is_dir()
                      and path.name.startswith('international-') and (path/'events.jsonl').is_file())
    if mode != 'load-only' and len(attempts) == 1:
        shutil.copytree(output, attempts[0]/'perception-load')
        print(f'Workload timing saved with {attempts[0]}', flush=True)
    elif mode != 'load-only' and run_status == 0:
        raise RuntimeError(f'Unable to identify the attempt folder. Workload is saved at {output}')
    return run_status or int(not workers_ok)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group(required=True)
    modes.add_argument('mode', choices=('load-only', 'stationary', 'run'), nargs='?')
    modes.add_argument('--worker', choices=ROLES)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--scale', choices=(1.0, 1.25), default=1.25, type=float)
    parser.add_argument('--timing-probes', action='store_true', help='Enable the external scheduler and task samplers')
    args = parser.parse_args()
    if args.worker:
        if args.output is None:
            parser.error('--worker requires --output')
        worker(args.output, args.worker, args.scale)
    else:
        sys.exit(supervise(args.mode, args.scale, args.timing_probes))
