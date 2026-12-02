"""Own the arrival-driven sign worker and its inputs for an Obstacle mission."""

from contextlib import ExitStack
import hashlib
import json
import math
import os
from pathlib import Path
import stat
import subprocess
import sys
import threading
import time

from live_perception_navigation import MAX_INPUT_AGE_S


ROOT = Path(__file__).resolve().parents[2]
BENCH = ROOT / 'tools/measurement/obstacle_bench'
DEPTH_IDS = {
    'left': 'usb-SIPEED_SIPEED_Meta_Sense_Lite_202206_D1D912-if00-port0',
    'right': 'usb-SIPEED_SIPEED_Meta_Sense_Lite_202206_29F412-if00-port0',
}
DETECTOR_MODE = 'lean-rules-nofoot-sweep-native-fast-colour'
DEPTH_LAG_S = .060
PROFILE_SWITCHES = (
    'RANGE_COLOUR', 'DEADLINE_EVIDENCE', 'RGB_HISTORY', 'LIDAR_ASSOCIATED_HEIGHT',
    'EARLIER_RANGE_EVIDENCE', 'FAR_BACKGROUND_PROMPT', 'PAIRED_SHORT',
    'RANGE_HEIGHT_CONSENSUS', 'DEPTH_POSE_RECHECK', 'CORROBORATED_DEPTH_TIMING',
    'SPARSE_RGB', 'ROUTE_FROM_PERCEPTION', 'FAST_LAPS',
)


class DepthFeed:
    def __init__(self, mailbox, admit_input):
        self.details = {}
        self.mailbox = mailbox
        self.admit_input = admit_input

    def write(self, stamp, payload, **meta):
        if not self.details['unit_confirmed']:
            raise RuntimeError('Depth stream has unverified units')
        received = stamp * 1e-9
        if self.admit_input(received, received - DEPTH_LAG_S):
            self.mailbox.put(dict(received=received, validated_sen0581=True, **meta), payload)


class CompetitionObstacleRuntime:
    def __init__(self, recording, calibration, kernel, record_bytes=0, *, rolling_observation=False,
                 rolling_preview=False, depth_devices=None):
        self.directory = Path(recording) / 'obstacle'
        self.mail = self.directory / 'inputs'
        self.calibration = Path(calibration)
        self.kernel = Path(kernel)
        self.record_bytes = record_bytes
        self.rolling_observation = rolling_observation
        self.rolling_preview = rolling_preview
        self.depth_devices = ({side: Path('/dev/serial/by-id') / name for side, name in DEPTH_IDS.items()}
                              if depth_devices is None else depth_devices)
        self.stop = threading.Event()
        self.ready = threading.Event()
        self.launch = None
        self.plan = None
        self.error = None
        self.lock_generation = None
        self.worker = None
        self.measurement_start_t = math.inf
        self.input_health = {}
        self.first_measurements = {}
        self.startup_times = {}
        self.direction = None

    def __enter__(self):
        from shadow_transport import ACCEPTED_LIDAR_CAPACITY, Mailbox

        self.mail.mkdir(parents=True)
        # The estimator starts accepting sweeps as soon as the mode is known.
        # Give its producer a mailbox before localization and the camera worker start.
        Mailbox(self.mail, 'accepted_lidar', create=True, capacity=ACCEPTED_LIDAR_CAPACITY).close()
        return self

    def __exit__(self, *exc):
        self.stop.set()
        if self.launch is not None:
            self.launch.join()
        (self.directory / 'startup.json').write_text(json.dumps(dict(
            self.startup_times, direction=self.direction,
            measurement_start_t=self.measurement_start_t if math.isfinite(self.measurement_start_t) else None,
            first_measurements=self.first_measurements, error=self.error), indent=2)+'\n', encoding='utf-8')

    def prepare(self, slots, estimator):
        if not self.stop.is_set() and self.launch is None:
            self.slots = tuple(slots)
            self.launch = threading.Thread(target=self._run, args=(estimator,),
                                           name='obstacle-sensor-owner', daemon=True)
            self.launch.start()

    def inputs_ready(self, now):
        ready = (self.ready.is_set() and not self.stop.is_set() and self.worker.poll() is None
                 and all(0 <= now-self.input_health.get(source, -math.inf) <= MAX_INPUT_AGE_S
                         for source in ('rgb', 'left', 'right')))
        if ready:
            self.startup_times.setdefault('inputs_ready_t', now)
        return ready

    def allow_inputs_after(self, cutoff):
        self.measurement_start_t = cutoff

    def admit_input(self, source, received, captured):
        if self.stop.is_set() or not (math.isfinite(received) and 0 <= received-captured):
            return False
        self.input_health[source] = captured
        if captured < self.measurement_start_t:
            return False
        self.first_measurements.setdefault(source, dict(received=received, captured=captured))
        return True

    def select(self, direction):
        from live_perception_navigation import CompetitionObstaclePlan

        if self.ready.is_set() and not self.stop.is_set() and self.plan is None:
            self.plan = CompetitionObstaclePlan(self.signs, self.slots, direction, self.set_locked,
                                                rolling_observation=self.rolling_observation,
                                                rolling_preview=self.rolling_preview)
            self.direction = direction
            self.startup_times['direction_bound_t'] = time.monotonic()

    def set_locked(self, generation):
        self.lock_generation = generation

    def _run(self, estimator):
        from robot_core import cammanager
        from robot_core.localization_process import PosteriorReader
        from curve_shadow import ShadowFusion
        from localization_pose_trace import LocalizationPoseTrace, TRACE_NAME
        from live_perception_navigation import MAILBOX_NAME, MAILBOX_SIZE, RECORD_ONLY
        from shadow_transport import Mailbox

        try:
            with ExitStack() as stack:
                depth_devices = self.depth_devices
                device_info = [path.stat() for path in depth_devices.values()]
                if not all(stat.S_ISCHR(info.st_mode) for info in device_info) or len({i.st_rdev for i in device_info}) != 2:
                    raise ValueError('The two SEN0581 paths must resolve to distinct serial devices')
                calibration_bytes = self.calibration.read_bytes()
                calibration = json.loads(calibration_bytes)
                if set(calibration['floors']) != {'left', 'right'}:
                    raise ValueError('The obstacle calibration must contain both depth floors')
                # The worker receives only legal, map-frame slot coordinates.
                calibration['legal_slots'] = {slot['id']: [slot['x'] + 1.5, slot['y'] + 1.5] for slot in self.slots}
                settings = self.directory / 'calibration.json'
                settings.write_text(json.dumps(calibration, allow_nan=False), encoding='utf-8')
                identity = dict(direction=None, processing=DETECTOR_MODE,
                                calibration_sha256=hashlib.sha256(calibration_bytes).hexdigest(),
                                kernel_sha256=hashlib.sha256(self.kernel.read_bytes()).hexdigest(),
                                exposure_us=16000, rgb_fps=15,
                                depth_devices={side: str(path) for side, path in depth_devices.items()},
                                native_capture_limit_bytes=self.record_bytes)
                profile_path = self.directory / 'profile.json'
                profile_path.write_text(json.dumps(identity, indent=2)+'\n', encoding='utf-8')
                trace = stack.enter_context(LocalizationPoseTrace(self.directory / TRACE_NAME, flush_period=.015))
                trace.start(PosteriorReader(estimator.bus), ShadowFusion.qualified_pose)
                env = {key: value for key, value in os.environ.items() if not key.startswith('CARLTRON_SURVEY_')}
                env.update({f'CARLTRON_SURVEY_{key}': '1' for key in PROFILE_SWITCHES})
                env['CARLTRON_SURVEY_NATIVE_SLOTS'] = str(self.kernel)
                argv = ['nice', '-n', '5']
                control_cpu = int(env.get('CARLTRON_CONTROL_CPU', '3'))
                allowed = (os.sched_getaffinity(0) & {0, 1}) - {control_cpu}
                if allowed:
                    argv += ['taskset', '-c', ','.join(map(str, sorted(allowed)))]
                argv += [sys.executable, '-B', str(BENCH / 'live_perception_shadow.py'), '--output', str(self.mail),
                         '--calibration', str(settings), '--mode', 'shadow', '--reuse-lidar',
                         '--accepted-lidar', '--accepted-lidar-existing', '--processing', DETECTOR_MODE,
                         '--early-short-colour', '--standard-clearance', '--skip-idle-polls', '--keep-cross-stream']
                if self.record_bytes:
                    argv += ['--record-inputs-bytes', str(self.record_bytes)]
                log = stack.enter_context((self.directory / 'worker.log').open('wb'))
                worker = subprocess.Popen(argv, env=env, stdout=log, stderr=log)
                self.worker = worker
                stack.callback(self._stop_worker, worker)
                ready_file = self.mail / 'ready.json'
                for _ in range(400):
                    if worker.poll() is not None:
                        raise RuntimeError('Sign worker exited during startup')
                    if ready_file.is_file():
                        self.startup_times['sign_worker_ready_t'] = json.loads(ready_file.read_bytes())['ready_t']
                        break
                    if self.stop.wait(.025):
                        return
                else:
                    raise RuntimeError('Sign worker did not initialize')
                self.signs = Mailbox(self.mail, MAILBOX_NAME, capacity=MAILBOX_SIZE)
                stack.callback(self.signs.close)
                rgb = Mailbox(self.mail, 'rgb')
                stack.callback(rgb.close)
                self.rgb = rgb
                self.camera_clock_offset_ns = cammanager.now_boottime_ns() - time.monotonic_ns()
                camera = cammanager.CamManager(frame_observer=self.camera_frame, exposure_usec=16000,
                                               debug_save_dir=str(self.directory / 'camera'))
                stack.callback(camera.close)
                readers = []
                stack.callback(self._stop_readers, readers)
                for side, path in depth_devices.items():
                    reader = threading.Thread(target=self.read_depth, args=(side, path), daemon=True)
                    readers.append(reader)
                    reader.start()
                stack.callback(self.ready.clear)
                self.ready.set()
                while not self.stop.wait(.050):
                    if worker.poll() is not None:
                        raise RuntimeError('Sign worker exited')
                    if identity['direction'] is None and self.direction is not None:
                        identity['direction'] = self.direction
                        profile_path.write_text(json.dumps(identity, indent=2)+'\n', encoding='utf-8')
                    if self.lock_generation is not None and not (self.mail / RECORD_ONLY).exists():
                        marker = self.mail / RECORD_ONLY
                        pending = marker.with_suffix('.next')
                        pending.write_text(str(self.lock_generation), encoding='ascii')
                        pending.replace(marker)
        except Exception as error:
            self.error = str(error)
            (self.directory / 'error.txt').write_text(self.error + '\n', encoding='utf-8')
        finally:
            self.ready.clear()

    @staticmethod
    def _stop_worker(worker):
        if worker.poll() is None:
            worker.terminate()
            try:
                worker.wait(3)
            except subprocess.TimeoutExpired:
                worker.kill()
                worker.wait()

    def _stop_readers(self, readers):
        self.stop.set()
        for reader in readers:
            reader.join()

    def read_depth(self, side, path):
        from capture_pi import depth
        from shadow_transport import Mailbox

        mailbox = Mailbox(self.mail, side)
        try:
            while not self.stop.is_set():
                try:
                    depth(DepthFeed(mailbox, lambda received, captured: self.admit_input(side, received, captured)),
                          self.stop, str(path))
                except (OSError, RuntimeError) as error:
                    print(f'Depth stream {side} will retry ({error})', file=sys.stderr)
                    self.stop.wait(.4)
        finally:
            mailbox.close()

    def camera_frame(self, request, buffer, planes, config, received_ns, published_ns=None):
        from robot_core import cammanager

        status = buffer.metadata.status
        try:
            code = int(status)
        except (TypeError, ValueError):
            code = getattr(status, 'value', 0 if 'Success' in str(status) else None)
        if code != 0 or buffer.metadata.sequence % 2:
            return
        width, height, stride = int(config.size.width), int(config.size.height), int(config.stride)
        colour_space = str(config.color_space)
        if ((width, height) != (1100, 1100) or str(config.pixel_format) != 'YUV420'
                or 'sYCC' not in colour_space or sum(map(len, planes)) != stride * height * 3 // 2):
            return
        controls = cammanager.lc.controls
        timestamp = request.metadata.get(controls.SensorTimestamp)
        exposure = request.metadata.get(controls.ExposureTime)
        if timestamp is not None:
            captured = (timestamp-self.camera_clock_offset_ns)*1e-9
            received = (published_ns or received_ns)*1e-9
            if not self.admit_input('rgb', received, captured):
                return
            self.rgb.put(dict(width=width, height=height, stride=stride, colour_space=colour_space,
                              exposure_us=int(exposure) if exposure is not None else None,
                              capture=captured, received=received), planes)

    def sample(self, generation, now, args, *, bay_departure=False):
        # A frozen route can survive loss of the producer in the same frame.
        plan = self.plan
        if plan is not None and (plan.profile.frozen is not None or self.ready.is_set()):
            return plan.sample(generation, now, args, bay_departure=bay_departure)
        return (), False
