"""Run the scored obstacle detector against live inputs without command authority."""

import argparse
from collections import Counter, deque
from contextlib import ExitStack, nullcontext
from functools import lru_cache
import json
import math
import os
from pathlib import Path
from queue import Empty, Full, Queue
import signal
from threading import Event, Thread
import time
from types import SimpleNamespace

import numpy as np

from accepted_lidar_geometry import registered_rays
from benchmark_arrival_slots import cv2, search
from body_frame_presence import RelativePresence
from causal_pose import CausalPose, LiveCausalPose
from localization_pose_trace import TRACE_NAME
from native_colour import planes_from_buffer
from replay_perception_policy import MODES, ReplayPolicy
from score_survey_frames import slots
from sen0581 import Parser
from serve_full_perception import Recording
from shadow_transport import ACCEPTED_LIDAR_CAPACITY, CAPACITY, Mailbox
from sparse_camera_colour import NativeRGBGrid
from survey_floor_contrast import floor_contrast
from survey_perception_models import dynamic_floor


def atomic_json(path, payload):
    temporary = path.with_suffix(".partial")
    temporary.write_text(json.dumps(payload, allow_nan=False, indent=2)+"\n", encoding="utf-8")
    temporary.replace(path)


class InputCapture:
    """Save immutable mailbox payloads without blocking detector or sensor owners."""

    def __init__(self, directory, limit_bytes):
        self.directory, self.limit_bytes = directory, limit_bytes
        self.queue = Queue(maxsize=24)
        self.done = Event()
        self.written = Counter()
        self.size = 0
        self.dropped = 0
        self.error = None
        self.cpu_s = 0.
        self.writer = Thread(target=self.write, name="perception-input-capture", daemon=True)
        self.writer.start()

    def submit(self, entry, payload):
        if self.error:
            self.dropped += 1
            return
        try:
            self.queue.put_nowait((entry, payload))
        except Full:
            self.dropped += 1

    def write(self):
        start_cpu = time.thread_time()
        try:
            with ((self.directory/"inputs.bin").open("xb", buffering=0) as binary,
                  (self.directory/"inputs.jsonl").open("x", encoding="utf-8") as index):
                while True:
                    try:
                        entry, payload = self.queue.get(timeout=.05)
                    except Empty:
                        if self.done.is_set():
                            break
                        continue
                    if self.size + len(payload) > self.limit_bytes:
                        raise OSError("The diagnostic input capture reached its byte limit")
                    if binary.write(payload) != len(payload):
                        raise OSError("Incomplete diagnostic input write")
                    index.write(json.dumps(dict(entry, offset=self.size, size=len(payload)), allow_nan=False)+"\n")
                    self.size += len(payload)
                    self.written[entry["source"]] += 1
        except (OSError, ValueError) as error:
            self.error = str(error)
        finally:
            self.cpu_s = time.thread_time()-start_cpu

    def finish(self):
        self.done.set()
        self.writer.join(timeout=3.)
        if self.writer.is_alive():
            self.error = "The diagnostic input writer did not finish"
        return dict(written=self.written, size=self.size, dropped=self.dropped, error=self.error, cpu_s=self.cpu_s)


def convert_rgb(metadata, payload):
    width, height = metadata["width"], metadata["height"]
    if (width, height) != (1100, 1100) or "sYCC" not in metadata["colour_space"]:
        raise ValueError("Expected the calibrated 1100-square full-range YUV420 camera")
    y, cb, cr = planes_from_buffer(payload, width, height, metadata["stride"])
    cb = cv2.resize(cb, (width, height), interpolation=cv2.INTER_NEAREST)
    cr = cv2.resize(cr, (width, height), interpolation=cv2.INTER_NEAREST)
    return cv2.cvtColor(cv2.merge((y, cr, cb)), cv2.COLOR_YCrCb2RGB)


def ros_receiver(directory, stop, status):
    try:
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import LaserScan

        context = Context()
        rclpy.init(args=[], context=context)
        try:
            node = rclpy.create_node("survey_perception_shadow_scan", context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            mailbox = Mailbox(directory, "lidar")
            try:
                def receive(scan):
                    now = time.monotonic()
                    stamp = scan.header.stamp
                    age = (node.get_clock().now().nanoseconds-stamp.sec*10**9-stamp.nanosec)*1e-9
                    interval = scan.time_increment
                    if (stamp.sec <= 1 or not -.02 <= age <= .35 or not 0 < interval < .002
                            or not scan.ranges or age-(len(scan.ranges)-1)*interval/2 < -.002):
                        status["invalid_scan_clock"] += 1
                        return
                    ranges = np.asarray(scan.ranges, dtype="<f4")
                    meta = dict(received=now, capture=now-age, time_increment=interval,
                                angle_min=scan.angle_min, angle_increment=scan.angle_increment,
                                range_min=scan.range_min, range_max=scan.range_max)
                    if not mailbox.put(meta, (ranges,)):
                        status["scan_handoff_busy"] += 1

                node.create_subscription(LaserScan, "/scan", receive,
                                         QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
                status["ready"] = True
                while not stop.is_set() and context.ok():
                    executor.spin_once(timeout_sec=.025)
            finally:
                mailbox.close()
                executor.shutdown()
                node.destroy_node()
        finally:
            if context.ok():
                rclpy.shutdown(context=context)
    except Exception as error:
        status["error"] = f"{type(error).__name__}: {error}"
        stop.set()


class PoseFeed:
    def __init__(self, path, *, incremental=False):
        self.path = path
        self.stream = None
        self.tail = b""
        self.rows = deque(maxlen=300)
        self.invalid = deque(maxlen=300)
        self.model = LiveCausalPose(self.rows.maxlen) if incremental else CausalPose([])
        self.incremental = incremental
        self.qualified = 0
        self.unqualified = 0
        self.ordered = True
        self.byte_offset = 0

    def refresh(self, up_to=None):
        if self.stream is None:
            try:
                self.stream = self.path.open("rb")
            except FileNotFoundError:
                return
        chunk = self.stream.read(-1 if up_to is None else max(0, up_to-self.byte_offset))
        if not chunk:
            return
        self.byte_offset += len(chunk)
        *lines, self.tail = (self.tail+chunk).split(b"\n")
        added, invalid = [], []
        for line in lines:
            row = json.loads(line)
            available = row["available_s"]
            if row["qualified"]:
                entry = row["pose_s"], available, row["x_m"], row["y_m"], row["yaw_rad"]
                self.qualified += 1
                if not self.rows or entry[0] != self.rows[-1][0]:
                    if self.rows and entry[0] < self.rows[-1][0]:
                        self.ordered = False
                    self.rows.append(entry)
                    added.append(entry)
            else:
                self.unqualified += 1
                self.invalid.append(available)
                invalid.append(available)
        if self.incremental and self.ordered:
            self.model.extend(added, invalid)
        elif added or invalid:
            self.model = CausalPose(self.rows, invalid=self.invalid, ordered=self.ordered)

    def close(self):
        if self.stream is not None:
            self.stream.close()


class LiveRun(Recording):
    """The minimal live input interface for the same arrival-driven rules."""

    def __init__(self, calibration, pose_path, mailboxes, log, stop, analyse, *, compact=False, retained_rgb=1):
        self.lens = calibration["lens"]
        self.rgb_alignment = calibration["rgb_alignment"]
        self.floors = calibration["floors"]
        self.depth_lag_s = .060
        self.field_size, self.island = 3., (1., 1., 2., 2.)
        self.targets = {name: point+1.5 for section in ("bottom", "left", "top", "right")
                        for name, point in slots(section)}
        for gate, x in zip((0, 50, 100), (1., 1.5, 2.)):
            self.targets[f"bottom_40_{gate}"] = np.array([x, .40])
        if "legal_slots" in calibration:
            self.targets = {key: np.asarray(point, dtype=float) for key, point in calibration["legal_slots"].items()}
        self.template_slots = np.array(list(self.targets.values()))
        self.start = time.monotonic()
        self.poses = PoseFeed(pose_path, incremental=compact)
        self.keep_cross_stream = False
        self.packet_receipt = None
        self.packet_started = None
        self.capture = None
        self.output_directory = None
        self.on_ready = None
        self.navigation_signs = None
        self.record_after_discovery = os.environ.get('CARLTRON_SURVEY_FAST_LAPS') == '1'
        self.available = {"rgb": ([], [])}
        self.camera = {}
        self.raw_images = {}
        self.latest_rgb = None
        self.retained_rgb = retained_rgb
        self.depth = {side: ([], {}, None) for side in ("left", "right")}
        self.validated_depth = {side: set() for side in self.depth}
        self.floor_history = {}
        self.sweeps = {}
        self.accepted_lidar = 'accepted_lidar' in mailboxes
        self.accepted_rays = None
        self.cropped_relative_rgb = False
        self.skip_idle_pose_poll = False
        self.last_accepted = None
        self.parked_pose = None
        self.accepted_ages = deque(maxlen=8000)
        self.cpu_samples = []
        self.stage_timing = None
        self.stage_samples = []
        self.thread_cpu_samples = []
        self.input_samples = []
        self.times = {"lidar": {}}
        self.mailboxes, self.log, self.stop, self.analyse = mailboxes, log, stop, analyse
        self.relative_tracker = RelativePresence()
        self.sequences = dict.fromkeys(mailboxes, 0)
        self.counts = Counter()
        self.metrics = {key: deque(maxlen=8000) for key in mailboxes}
        self.gaps = {key: deque(maxlen=8000) for key in mailboxes}
        self.exposures = Counter()
        self.first_input = {}
        self.last_input = {}
        self.delivery = {key: deque(maxlen=8000) for key in mailboxes}

    def pose(self, stamp, available_s=None):
        available = stamp if available_s is None else available_s
        pose = self.poses.model.at(stamp, available)
        if pose is None and self.parked_pose is not None:
            generation, midpoint, arrived, fixed = self.parked_pose
            if generation <= stamp and abs(stamp-midpoint) <= .075 and 0 <= available-arrived <= .12:
                return (np.asarray(fixed[:2]), fixed[2]), "parked_bay"
        return pose, "onboard"

    rgb_pose = pose

    def camera_payload(self, index):
        return self.raw_images[index]

    @lru_cache(maxsize=2)
    def image(self, index):
        metadata, payload = self.camera_payload(index)
        return convert_rgb(metadata, payload), metadata.get("exposure_us")

    @lru_cache(maxsize=2)
    def rgb_grid(self, index):
        grid = NativeRGBGrid(*self.camera_payload(index))
        if grid.sampler is not None:
            self.counts["native_rgb_grids"] += 1
        return grid

    def depth_codes(self, side, index):
        _, packets, _ = self.depth[side]
        payload = packets[index]
        if index in self.validated_depth[side]:
            return np.frombuffer(payload, dtype=np.uint8, count=10000, offset=20).reshape(1, 100, 100)
        packet, = Parser().feed(payload)
        return np.frombuffer(packet.pixels, dtype=np.uint8).reshape(1, 100, 100)

    @lru_cache(maxsize=80)
    def depth_floor_sample(self, side, index, *, fast=False, native=False):
        data = self.depth_codes(side, index)
        turn, nominal = self.floors[side]
        trace = {}
        floor = dynamic_floor(data, turn, nominal, trace=trace, fast=fast, native=native)
        return np.rot90(data[0], turn), floor, trace["floor_samples"]

    def registered_sweep(self, index):
        if self.accepted_lidar:
            return self.accepted_rays, "accepted-midpoint-fit"
        midpoint, start, scan, _ = self.sweeps[index]
        ranges = scan["ranges"]
        beams = np.flatnonzero(np.isfinite(ranges) & (ranges >= scan["range_min"]) & (ranges <= scan["range_max"]))
        if len(beams):
            poses = self.poses.model.at_many(start+beams*scan["time_increment"], scan["received"])
            if np.isfinite(poses).all():
                yaw = poses[:, 2]
                origin = poses[:, :2]+.0975*np.column_stack((np.cos(yaw), np.sin(yaw)))
                angle = yaw+scan["angle_min"]+beams*scan["angle_increment"]
                rays = np.column_stack((np.cos(angle), np.sin(angle)))
                return ((origin, rays, ranges[beams]), midpoint, scan["received"]), "onboard"
        self.counts["lidar_unregistered_sweep"] += 1
        return None, None

    def publish(self, slot, event, received, source=None):
        finished = time.monotonic()
        receipt = received if self.packet_receipt is None else self.packet_receipt
        self.log.write(json.dumps(dict(event, slot_id=slot, source=source, input_receipt_s=receipt,
                                       input_started_s=self.packet_started, published_s=finished), allow_nan=False)+"\n")
        self.counts["publications"] += 1
        if self.navigation_signs is not None:
            self.navigation_signs.observe(slot, event, finished)

    def relative_presence(self, now, index):
        if index not in self.sweeps:
            return
        stamp, _, scan, _ = self.sweeps[index]

        def witness(point):
            rgb = self.latest_rgb
            if rgb is None or abs(self.camera[rgb].stamp-stamp) > .085:
                return None
            origin = np.array([4., 4.])
            sampler = self.rgb_grid(rgb).sample if self.cropped_relative_rgb else None
            image = None if sampler else self.image(rgb)[0]
            fit = floor_contrast(image, self.lens, (origin, 0.), origin+point, 8., (9., 9., 10., 10.),
                                 maximum_range_m=2.15, colour_only=True, sampler=sampler)
            return rgb if fit.get("colour") and abs(fit["offset_mm"]) <= 35 else None

        for point in self.relative_tracker.update(now, scan, witness):
            self.publish(None, dict(t=now-self.start, capture_s=stamp, xy_robot_m=point.tolist(),
                                    presence=True), now, "lidar_relative")
            self.counts["body_relative_publications"] += 1

    def install(self, source, sequence, now, meta, payload, *, available=None, accepted=None):
        if source == "rgb":
            self.camera[sequence] = SimpleNamespace(stamp=meta["capture"], available=now if available is None else available)
            self.raw_images[sequence] = meta, payload
            self.latest_rgb = sequence
            while len(self.camera) > self.retained_rgb:
                previous = next(iter(self.camera))
                del self.camera[previous], self.raw_images[previous]
            return sequence
        if source == "accepted_lidar":
            midpoint, generation = meta["midpoint"], meta["map_generation"]
            age = time.monotonic()-midpoint
            follows_prior = (self.last_accepted is None or
                             (midpoint > self.last_accepted[1] and
                              (generation == self.last_accepted[0] or
                               self.navigation_signs is not None and generation > self.last_accepted[0])))
            qualified = (0 <= age <= .200 and 0 < generation <= midpoint
                         and follows_prior)
            if not (qualified if accepted is None else accepted):
                self.counts["accepted_lidar_ignored"] += 1
                return None
            self.last_accepted = generation, midpoint
            self.parked_pose = (generation, midpoint, now, meta['pose']) if meta.get('parked') else None
            self.accepted_ages.append(age)
            self.accepted_rays = (registered_rays(meta, payload), midpoint, meta["scan_receipt"])
            self.times["lidar"].clear()
            self.times["lidar"][sequence] = midpoint
            return sequence
        if source == "lidar":
            self.sweeps.clear()
            start = meta["capture"]
            ranges = np.frombuffer(payload, dtype="<f4")
            midpoint = start+(len(ranges)-1)*meta["time_increment"]/2
            self.sweeps[sequence] = midpoint, start, dict(meta, ranges=ranges), True
            if self.accepted_lidar:
                if self.pose(midpoint, now)[0] is None:
                    self.relative_presence(now, sequence)
                return None
            self.times["lidar"].clear()
            self.times["lidar"][sequence] = midpoint
            return sequence
        stamps, packets, _ = self.depth[source]
        index = len(stamps)
        stamps.append(now)
        packets[index] = payload
        validated = self.validated_depth[source]
        if meta.get("validated_sen0581") and len(payload) == 10022:
            validated.add(index)
        # The stable floor model may revisit every packet in the last 450 ms.
        while packets and now-stamps[next(iter(packets))] > .52:
            previous = next(iter(packets))
            del packets[previous]
            validated.discard(previous)
        return index

    def live_events(self):
        from live_perception_navigation import RECORD_ONLY

        if self.on_ready is not None:
            self.on_ready()
        last = 0.
        record_generation = None
        next_capture_check = 0.
        while not self.stop.is_set():
            if self.navigation_signs is not None:
                self.navigation_signs.flush(time.monotonic())
            if not self.skip_idle_pose_poll:
                self.poses.refresh()
            wall = time.monotonic()
            output = self.capture.directory if self.capture is not None else self.output_directory
            if self.record_after_discovery and self.navigation_signs is not None and output is not None and wall >= next_capture_check:
                path = output/RECORD_ONLY
                try:
                    record_generation = float(path.read_text(encoding='ascii'))
                except FileNotFoundError:
                    record_generation = None
                next_capture_check = wall+.05
            if self.poses.qualified and len(self.last_input) == len(self.mailboxes) and (
                    not self.cpu_samples or wall-self.cpu_samples[-1][0] >= 1.):
                self.cpu_samples.append((wall, time.process_time()))
                self.input_samples.append((wall, dict(self.counts)))
                if self.stage_timing:
                    self.thread_cpu_samples.append((wall, time.thread_time_ns()))
                    self.stage_samples.append((wall, self.stage_timing.snapshot()))
            pending = []
            for source, mailbox in self.mailboxes.items():
                item = mailbox.take(self.sequences[source], hint=self.skip_idle_pose_poll)
                if item:
                    sequence, meta, payload = item
                    self.counts[source+"_overwritten"] += sequence-self.sequences[source]-1
                    self.sequences[source] = sequence
                    pending.append((meta["received"], source, sequence, meta, payload))
            if not pending:
                self.stop.wait(.004)
            elif self.skip_idle_pose_poll:
                self.poses.refresh()
            for now, source, sequence, meta, payload in sorted(pending):
                previous = self.last_input.get(source)
                if self.keep_cross_stream and previous is not None and now < previous:
                    self.counts[source+"_clock_regression"] += 1
                    continue
                self.first_input.setdefault(source, now)
                if previous is not None:
                    self.gaps[source].append(now-previous)
                self.last_input[source] = now
                self.counts[source] += 1
                if source == "rgb":
                    self.exposures[meta.get("exposure_us") or 0] += 1
                began = time.monotonic()
                if now < last:
                    if not self.keep_cross_stream:
                        self.counts[source+"_out_of_order"] += 1
                        continue
                    self.counts[source+"_late_across_streams"] += 1
                last = max(last, now)
                if (self.navigation_signs is not None and record_generation is not None
                        and self.navigation_signs.generation == record_generation and began-now <= .100
                        and (source != 'accepted_lidar' or meta['map_generation'] == record_generation)):
                    if self.capture is not None:
                        self.capture.submit(dict(source=source, sequence=sequence, metadata=meta, available_s=last,
                            started_s=began, pose_bytes=self.poses.byte_offset, yielded=False, record_only=True), payload)
                    self.navigation_signs.sensor(source, now, record_generation if source == 'accepted_lidar' else None)
                    self.counts[source+'_record_only'] += 1
                    continue
                if self.analyse and began-now <= .100:
                    scope = self.stage_timing.scope("unwrapped "+source) if self.stage_timing else nullcontext()
                    with scope:
                        self.packet_receipt, self.packet_started = now, began
                        try:
                            index = self.install(source, sequence, now, meta, payload, available=last)
                            if self.capture is not None:
                                self.capture.submit(dict(source=source, sequence=sequence, metadata=meta,
                                    available_s=last, started_s=began, pose_bytes=self.poses.byte_offset,
                                    yielded=index is not None), payload)
                            if index is not None:
                                self.counts[source+"_analysed"] += 1
                                if self.navigation_signs is not None:
                                    generation = self.last_accepted[0] if source == 'accepted_lidar' else None
                                    self.navigation_signs.sensor(source, now, generation)
                                yield last, "lidar" if source == "accepted_lidar" else source, index
                        finally:
                            self.packet_receipt = self.packet_started = None
                elif not self.analyse and self.capture is not None and began-now <= .100:
                    # Keep the recording traffic in the detector-off timing comparison.
                    self.capture.submit(dict(source=source, sequence=sequence, metadata=meta,
                        available_s=last, started_s=began, pose_bytes=self.poses.byte_offset,
                        yielded=False), payload)
                    self.counts[source+"_captured"] += 1
                elif self.analyse or self.capture is not None:
                    self.counts[source+"_expired"] += 1
                finished = time.monotonic()
                self.metrics[source].append(finished-began)
                self.delivery[source].append(finished-now)

    def report(self):
        def distribution(seconds):
            return dict(zip(("p50", "p95", "p99", "max"), (np.percentile(seconds, (50, 95, 99, 100))*1000).tolist())) if seconds else {}

        return dict(counts=self.counts, exposure_us=self.exposures, start_monotonic_s=self.start,
                    active_cpu_samples=self.cpu_samples, accepted_lidar_age_ms=distribution(self.accepted_ages),
                    slots={key: point.tolist() for key, point in self.targets.items()},
                    qualified_pose_rows=self.poses.qualified,
                    unqualified_pose_rows=self.poses.unqualified, elapsed_s=time.monotonic()-self.start,
                    interval_ms={key: distribution(samples) for key, samples in self.gaps.items()},
                    compute_ms={key: distribution(samples) for key, samples in self.metrics.items()},
                    receipt_to_finish_ms={key: distribution(samples) for key, samples in self.delivery.items()},
                    observed_hz={key: (self.counts[key]-1)/max(.001, stamp-self.first_input[key])
                                 for key, stamp in self.last_input.items()})


def run_worker(args):
    stop = Event()
    for name in ("SIGTERM", "SIGINT"):
        signal.signal(getattr(signal, name), lambda *_: stop.set())
    cv2.setNumThreads(1)
    status = Counter()
    receiver = Thread(target=ros_receiver, args=(args.output, stop, status), daemon=True)
    range_colour = os.environ.get("CARLTRON_SURVEY_RANGE_COLOUR") == "1"
    deadline_evidence = os.environ.get("CARLTRON_SURVEY_DEADLINE_EVIDENCE") == "1"
    history_colour = os.environ.get("CARLTRON_SURVEY_RGB_HISTORY") == "1"
    lidar_association = os.environ.get("CARLTRON_SURVEY_LIDAR_ASSOCIATED_HEIGHT") == "1"
    earlier_range_evidence = os.environ.get("CARLTRON_SURVEY_EARLIER_RANGE_EVIDENCE") == "1"
    far_background_prompt = os.environ.get("CARLTRON_SURVEY_FAR_BACKGROUND_PROMPT") == "1"
    paired_short = os.environ.get("CARLTRON_SURVEY_PAIRED_SHORT") == "1"
    range_height_consensus = os.environ.get("CARLTRON_SURVEY_RANGE_HEIGHT_CONSENSUS") == "1"
    depth_pose_recheck = os.environ.get("CARLTRON_SURVEY_DEPTH_POSE_RECHECK") == "1"
    corroborated_depth_timing = os.environ.get("CARLTRON_SURVEY_CORROBORATED_DEPTH_TIMING") == "1"
    route_from_perception = os.environ.get("CARLTRON_SURVEY_ROUTE_FROM_PERCEPTION") == "1"
    short_seat_rgb = os.environ.get("CARLTRON_OBSTACLE_SHORT_SEAT_RGB") == "1"
    floor_clearance = os.environ.get("CARLTRON_OBSTACLE_FLOOR_CLEARANCE") == "1"
    volume_clearance = os.environ.get("CARLTRON_OBSTACLE_VOLUME_CLEARANCE") == "1"
    receipt = dict(mode=args.mode, processing=args.processing, accepted_lidar=args.accepted_lidar,
                   early_short_colour=args.early_short_colour, standard_clearance=args.standard_clearance,
                   range_colour=range_colour, deadline_evidence=deadline_evidence, history_colour=history_colour,
                   lidar_association=lidar_association, earlier_range_evidence=earlier_range_evidence,
                   far_background_prompt=far_background_prompt, paired_short=paired_short,
                   range_height_consensus=range_height_consensus, depth_pose_recheck=depth_pose_recheck,
                   corroborated_depth_timing=corroborated_depth_timing,
                   route_from_perception=route_from_perception,
                   short_seat_rgb=short_seat_rgb,
                   floor_clearance=floor_clearance,
                   volume_clearance=volume_clearance,
                   error=None)
    if hasattr(os, "sched_getaffinity"):
        receipt["available_cpus"] = sorted(os.sched_getaffinity(0))
    started_cpu = time.process_time()
    try:
        with ExitStack() as stack:
            mailboxes = {}
            for source in CAPACITY:
                mailbox = Mailbox(args.output, source, create=True)
                stack.callback(mailbox.close)
                mailboxes[source] = mailbox
            if args.accepted_lidar:
                mailbox = Mailbox(args.output, "accepted_lidar", create=not getattr(args, "accepted_lidar_existing", False),
                                  capacity=ACCEPTED_LIDAR_CAPACITY)
                stack.callback(mailbox.close)
                mailboxes["accepted_lidar"] = mailbox
            calibration = json.loads(args.calibration.read_bytes())
            output = stack.enter_context((args.output/"decisions.jsonl").open("x", encoding="utf-8", buffering=1))
            policy = (ReplayPolicy(args.processing, two_depth_votes=args.early_short_colour,
                                   standard_clearance=args.standard_clearance, range_colour=range_colour,
                                   deadline_evidence=deadline_evidence, history_colour=history_colour,
                                   lidar_association=lidar_association, earlier_range_evidence=earlier_range_evidence,
                                   far_background_prompt=far_background_prompt, paired_short=paired_short,
                                   range_height_consensus=range_height_consensus, depth_pose_recheck=depth_pose_recheck,
                                   corroborated_depth_timing=corroborated_depth_timing)
                      if args.processing else None)
            if policy is not None:
                policy.short_seat_rgb = short_seat_rgb
                policy.short_seat_volume_clearance = volume_clearance
            run = LiveRun(calibration, args.output.parent/TRACE_NAME, mailboxes, output, stop, args.mode == "shadow",
                          compact=bool(policy and policy.compact), retained_rgb=4 if history_colour else 1)
            run.output_directory = args.output
            run.keep_cross_stream = args.keep_cross_stream
            run.skip_idle_pose_poll = args.skip_idle_polls
            if route_from_perception:
                if not (args.mode == 'shadow' and args.accepted_lidar and corroborated_depth_timing):
                    raise ValueError('Live route input requires the qualified onboard detection profile')
                from live_perception_navigation import MAILBOX_NAME, MAILBOX_SIZE, FloorClearancePublisher, SignPublisher
                channel = Mailbox(args.output, MAILBOX_NAME, create=True, capacity=MAILBOX_SIZE)
                stack.callback(channel.close)
                publisher = FloorClearancePublisher if floor_clearance else SignPublisher
                run.navigation_signs = publisher(channel)
            if args.record_inputs_bytes:
                run.capture = InputCapture(args.output, args.record_inputs_bytes)
                stack.callback(lambda: receipt.update(input_capture=run.capture.finish()))
            if args.profile_stages:
                from stationary_stage_timing import perception_timing
                import sys
                run.stage_timing = perception_timing(sys.modules[__name__])
            stack.callback(run.poses.close)
            if args.reuse_lidar:
                status["source"] = "localization receiver"
            else:
                receiver.start()
                until = time.monotonic()+8
                while not status["ready"] and not stop.is_set() and time.monotonic() < until:
                    stop.wait(.02)
                if not status["ready"] or stop.is_set():
                    raise RuntimeError(status.get("error", "The shadow LiDAR subscription did not start"))
            run.on_ready = lambda: atomic_json(args.output/"ready.json",
                                               {"mode": args.mode, "ready_t": time.monotonic()})
            if args.mode == "shadow":
                run.cropped_relative_rgb = bool(policy and policy.fast_masks)
                receipt["detector"] = search(run, require_depth_after_lidar=True, consensus_depth=True,
                                             policy=policy)["samples"]
                if policy:
                    receipt["processing_counts"] = policy.metrics
            else:
                for _ in run.live_events():
                    pass
            receipt.update(run.report())
            receipt["stage_samples"] = run.stage_samples
            receipt["thread_cpu_samples"] = run.thread_cpu_samples
            receipt["input_samples"] = run.input_samples
            if status.get("error"):
                raise RuntimeError(status["error"])
    except Exception as error:
        receipt["error"] = f"{type(error).__name__}: {error}"
        raise
    finally:
        stop.set()
        if receiver.ident is not None:
            receiver.join(2.)
        receipt.update(cpu_s=time.process_time()-started_cpu, lidar_source=dict(status))
        atomic_json(args.output/"perception-summary.json", receipt)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--calibration", required=True, type=Path)
    parser.add_argument("--mode", choices=("baseline", "shadow"), required=True)
    parser.add_argument("--reuse-lidar", action="store_true")
    parser.add_argument("--processing", choices=MODES)
    parser.add_argument("--accepted-lidar", action="store_true")
    parser.add_argument("--accepted-lidar-existing", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--profile-stages", action="store_true")
    parser.add_argument("--skip-idle-polls", action="store_true")
    parser.add_argument("--keep-cross-stream", action="store_true")
    parser.add_argument("--early-short-colour", action="store_true")
    parser.add_argument("--standard-clearance", action="store_true")
    parser.add_argument("--record-inputs-bytes", type=int, default=0)
    run_worker(parser.parse_args())
