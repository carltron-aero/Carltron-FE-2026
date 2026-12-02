"""Connect the onboard sign detector to the competition mission owner."""

from contextlib import ExitStack
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time

from .international_rules import sign_for_navigation


LIB = Path(__file__).resolve().parents[3] / 'sign-detector'
BENCH = LIB / 'tools/measurement/obstacle_bench'
WORKER_PATHS = (BENCH, LIB / 'tools/localization', LIB / 'tools/measurement',
                LIB / 'tools/depth_bench')
SOURCES = ('accepted_lidar', 'rgb', 'left', 'right')
MAX_INPUT_AGE_S = .30


def detector_imports():
    for path in reversed(WORKER_PATHS):
        value = str(path)
        if value not in sys.path:
            sys.path.insert(0, value)


def load_calibration(payload):
    calibration = json.loads(payload)
    if (not isinstance(calibration, dict) or set(calibration) != {'lens', 'floors', 'rgb_alignment'}
            or not all(isinstance(value, dict) for value in calibration.values())
            or set(calibration['floors']) != {'left', 'right'}):
        raise ValueError('A sign calibration needs the fisheye lens, both depth floors and RGB alignment')
    for side, profile in calibration['floors'].items():
        if (not isinstance(profile, list) or len(profile) != 2 or type(profile[0]) is not int
                or profile[0] not in range(4) or not isinstance(profile[1], dict)):
            raise ValueError(f'Invalid calibrated depth floor for {side}')
    # Reject nonfinite inputs before the camera and motion owners start.
    json.dumps(calibration, allow_nan=False)
    return calibration


def fresh(packet, generation, now):
    if not packet or generation is None or packet.get('generation') != generation:
        return False
    times = packet.get('frame_times', {})
    return all(0 <= now - stamp <= MAX_INPUT_AGE_S for stamp in
               (packet.get('created', -math.inf), *(times.get(source, -math.inf) for source in SOURCES)))


def project_signs(obstacles, slots, signs):
    """Keep a known physical return pending until its passing colour is qualified."""
    projected = {slot['id']: sign_for_navigation(slot, None, True) for slot in obstacles}
    gate_candidates = {}
    for key, (color, height) in signs.items():
        if key in slots:
            slot = slots[key]
            along = slot['x'] if slot['section'] in ('bottom', 'top') else slot['y']
            gate = slot['section'], min((-1, 0, 1), key=lambda value: abs(along - .5 * value))
            gate_candidates.setdefault(gate, []).append((slot, color, height))
    for entries in gate_candidates.values():
        qualified = [(slot, color, height) for slot, color, height in entries
                     if color in ('red', 'green') and height in (50, 100, 150)]
        if len(qualified) == 1:
            slot, color, height = qualified[0]
            # The joint detector already qualified height, colour and slot.
            visible = color.upper()
            observed = dict(slot, known=True, current=True, confidence=.90, color=visible,
                            current_color=visible, known_color=visible, known_color_confidence=1.0,
                            color_trusted=True, color_trust_reason='onboard_perception')
            projected[slot['id']] = sign_for_navigation(observed, height, True)
            for other, _, _ in entries:
                if other['id'] != slot['id']:
                    projected.pop(other['id'], None)
        else:
            for slot, _, _ in entries:
                projected[slot['id']] = sign_for_navigation(dict(slot, known=True, current=True), None, True)
    return list(projected.values())


class LiveSignRuntime:
    def __init__(self, calibration, devices):
        self.calibration = calibration
        self.devices = devices
        self.resources = ExitStack()
        self.stop = threading.Event()
        self.sequence = 0
        self.snapshot = None

    def __enter__(self):
        self.directory = Path(self.resources.enter_context(tempfile.TemporaryDirectory(prefix='carltron-signs-')))
        return self

    def __exit__(self, *error):
        self.resources.close()

    def start(self, slots):
        import stat
        from . import cammanager
        detector_imports()
        from field_depth_input import depth
        from field_sign_events import MAILBOX_NAME, MAILBOX_SIZE
        from shadow_transport import Mailbox
        from localization_pose_trace import LocalizationPoseTrace, TRACE_NAME

        device_info = [path.stat() for path in self.devices.values()]
        if not all(stat.S_ISCHR(item.st_mode) for item in device_info) or len({item.st_rdev for item in device_info}) != 2:
            raise ValueError('Left and right depth paths must identify distinct serial devices')
        self.slots = {slot['id']: slot for slot in slots}
        record = dict(self.calibration, legal_slots={name: [row['x'] + 1.5, row['y'] + 1.5]
                                                    for name, row in self.slots.items()})
        input_file = self.directory / 'calibration.json'
        input_file.write_text(json.dumps(record), encoding='utf-8')
        self.mail = self.directory / 'inputs'
        self.mail.mkdir()
        self.trace = self.resources.enter_context(LocalizationPoseTrace(self.directory / TRACE_NAME, flush_period=.015))
        # The observer receives images and accepted scans via local memory, with no network listener.
        env = {key: value for key, value in os.environ.items() if not key.startswith('CARLTRON_SURVEY_')}
        env['PYTHONPATH'] = os.pathsep.join(map(str, WORKER_PATHS))
        env.update(dict.fromkeys(('CARLTRON_SURVEY_RANGE_COLOUR', 'CARLTRON_SURVEY_DEADLINE_EVIDENCE',
            'CARLTRON_SURVEY_RGB_HISTORY', 'CARLTRON_SURVEY_LIDAR_ASSOCIATED_HEIGHT',
            'CARLTRON_SURVEY_EARLIER_RANGE_EVIDENCE', 'CARLTRON_SURVEY_FAR_BACKGROUND_PROMPT',
            'CARLTRON_SURVEY_PAIRED_SHORT', 'CARLTRON_SURVEY_RANGE_HEIGHT_CONSENSUS',
            'CARLTRON_SURVEY_DEPTH_POSE_RECHECK', 'CARLTRON_SURVEY_CORROBORATED_DEPTH_TIMING', 'CARLTRON_SURVEY_SPARSE_RGB',
            'CARLTRON_SURVEY_ROUTE_FROM_PERCEPTION'), '1'))
        native = LIB / 'native-slot-kernels.so'
        if not native.is_file():
            raise RuntimeError('Build the onboard detector kernel before starting this profile')
        self.native_kernel_sha256 = sha256(native.read_bytes()).hexdigest()
        env['CARLTRON_SURVEY_NATIVE_SLOTS'] = str(native)
        log = self.resources.enter_context((self.directory / 'worker.log').open('w+', encoding='utf-8'))
        self.worker = subprocess.Popen(['nice', '-n', '5', sys.executable, '-B', str(BENCH / 'field_sign_worker.py'),
            '--output', str(self.mail), '--calibration', str(input_file), '--mode', 'shadow', '--reuse-lidar',
            '--accepted-lidar', '--processing', 'lean-rules-nofoot-sweep-native-fast-colour',
            '--early-short-colour', '--standard-clearance'], env=env, stdout=log, stderr=log)
        self.resources.callback(self.stop_worker)
        deadline = time.monotonic() + 10.
        while not (self.mail / 'ready.json').is_file():
            if self.worker.poll() is not None or time.monotonic() >= deadline:
                log.seek(0)
                raise RuntimeError(f'Onboard sign detector did not start. {log.read()[-1200:]}')
            time.sleep(.025)
        self.sign_mailbox = Mailbox(self.mail, MAILBOX_NAME, capacity=MAILBOX_SIZE)
        self.resources.callback(self.sign_mailbox.close)
        self.rgb = Mailbox(self.mail, 'rgb')
        self.resources.callback(self.rgb.close)
        self.camera_clock_offset_ns = cammanager.now_boottime_ns() - time.monotonic_ns()
        self.depth_threads = []
        self.resources.callback(self.stop_depth)
        for side, device in self.devices.items():
            box = Mailbox(self.mail, side)
            thread = threading.Thread(target=self.read_depth, args=(depth, box, device), daemon=True)
            thread.start()
            self.depth_threads.append(thread)

    def record_profile(self, run_directory, identity):
        record = dict(identity, native_kernel_sha256=self.native_kernel_sha256)
        path = Path(run_directory) / 'sign-profile.json'
        pending = path.with_suffix('.tmp')
        pending.write_text(json.dumps(record, indent=2, sort_keys=True) + '\n', encoding='utf-8')
        pending.replace(path)

    def stop_worker(self):
        if self.worker.poll() is None:
            self.worker.terminate()
            try:
                self.worker.wait(3)
            except subprocess.TimeoutExpired:
                self.worker.kill()
                self.worker.wait()

    def stop_depth(self):
        self.stop.set()
        for reader in self.depth_threads:
            reader.join(2)

    def read_depth(self, read, mailbox, device):
        class Feed:
            def __init__(self):
                self.details = {}

            def write(self, stamp, payload, **meta):
                if self.details.get('unit_confirmed'):
                    mailbox.put(dict(received=stamp * 1e-9, validated_sen0581=True, **meta), payload)

        try:
            while not self.stop.is_set():
                try:
                    read(Feed(), self.stop, str(device))
                except (OSError, RuntimeError) as error:
                    print(f'Depth stream {device.name} will retry: {error}', file=sys.stderr)
                    self.stop.wait(.4)
        finally:
            mailbox.close()

    def camera(self, request, buffer, planes, config, received_ns, published_ns=None):
        from . import cammanager
        status = buffer.metadata.status
        try:
            code = int(status)
        except (TypeError, ValueError):
            code = getattr(status, 'value', 0 if 'Success' in str(status) else None)
        if code != 0 or buffer.metadata.sequence % 2:
            return
        width, height, stride = int(config.size.width), int(config.size.height), int(config.stride)
        colour_space = str(config.color_space)
        if (width, height) != (1100, 1100) or str(config.pixel_format) != 'YUV420' or 'sYCC' not in colour_space:
            return
        if sum(map(len, planes)) != stride * height * 3 // 2:
            return
        controls = cammanager.lc.controls
        timestamp = request.metadata.get(controls.SensorTimestamp)
        if timestamp is not None:
            exposure = request.metadata.get(controls.ExposureTime)
            self.rgb.put(dict(width=width, height=height, stride=stride, colour_space=colour_space,
                              exposure_us=int(exposure) if exposure is not None else None,
                              capture=(timestamp - self.camera_clock_offset_ns) * 1e-9,
                              received=(published_ns or received_ns) * 1e-9), planes)

    def open_camera(self, **options):
        from . import cammanager
        return cammanager.CamManager(**options, exposure_usec=16000)

    def bind_estimator(self, estimator):
        from .localization_process import PosteriorReader
        from curve_shadow import ShadowFusion
        self.estimator = estimator
        self.trace.start(PosteriorReader(estimator.bus), ShadowFusion.qualified_pose)

    def sample(self, obstacles):
        packet = self.sign_mailbox.take(self.sequence, hint=True)
        if packet is not None:
            self.sequence, self.snapshot, _ = packet
        now = time.monotonic()
        generation = self.estimator.bus.seed.value
        same_epoch = self.snapshot and self.snapshot.get('generation') == generation
        signs = self.snapshot['signs'] if same_epoch else {}
        healthy = self.worker.poll() is None and fresh(self.snapshot, generation, now)
        return project_signs(obstacles, self.slots, signs), healthy
