"""Direct OTOS and LiDAR input to an independently scheduled competition filter."""
from collections import deque
import gc
import json
import multiprocessing as mp
import os
from pathlib import Path
import queue
import threading
import time

from .competition_estimator import make_worker
from .motion_process import FieldPose, LatestPacket, measurement_imports


def enable_independent_estimator(perception, report_file, *, native_map_clock=False, sign_input_directory=None):
    """Select the same owner before sensor delivery in the field runner and replay."""
    if not perception.args.motion_process or perception.competition_estimator is None:
        raise ValueError("Independent localization requires the competition motion owner and midpoint filter")
    field_fast_results = os.environ.get("CARLTRON_FAST_MAP_RESULTS") == "1"
    if field_fast_results and not (native_map_clock and perception.args.direct_lidar):
        raise ValueError("LiDAR result pipe requires the direct timestamped scan source")
    estimator = IndependentEstimator(report_file, record_shadow=perception.args.record_control_odometry,
                                     native_map_clock=native_map_clock,
                                     replay_map_transport=getattr(perception.args, "_replay_map_transport", False),
                                     replay_localization_cpu=getattr(perception.args, "_replay_localization_cpu", None),
                                     replay_fast_results=field_fast_results or
                                     getattr(perception.args, "_replay_fast_results", False),
                                     sign_input_directory=sign_input_directory)
    estimator.boot()
    perception.competition_estimator = estimator


class SensorTransport:
    def __init__(self, ctx):
        self.events = ctx.Queue(256)
        self.seed = ctx.Value("d", float("inf"))
        self.posterior = LatestPacket(ctx, 16384)
        self.otos_drops = ctx.RawValue("Q")
        self.scan_drops = ctx.RawValue("Q")
        self.latest_scan_submitted = ctx.RawValue("d")
        self.pending_faults = 0

    def otos(self, pose):
        if pose.t <= self.seed.value:
            return
        # Fresh object for the asynchronous queue feeder; the sensor owner also
        # uses the original pose for local propagation and speed feedback.
        status = pose.otos_status_raw | self.pending_faults
        values = (pose.t, pose.x, pose.y, pose.h, pose.vx, pose.vy, pose.vh,
                  status, pose.otos_status_read_s, pose.read_started_s, pose.read_completed_s)
        try:
            self.events.put_nowait(("otos", values, time.monotonic()))
        except queue.Full:
            self.otos_drops.value += 1
            self.pending_faults |= status & 0xc2
        else:
            self.pending_faults = 0

    def scan(self, scan, start, received, interval):
        if received <= self.seed.value:
            return
        packet = dict(received=received, stamp=start, ros_now=received, angle_min=scan.angle_min,
                      angle_increment=scan.angle_increment, time_increment=interval,
                      range_min=scan.range_min, range_max=scan.range_max, ranges=tuple(scan.ranges))
        try:
            self.events.put_nowait(("scan", packet, time.monotonic()))
        except queue.Full:
            self.scan_drops.value += 1
        else:
            self.latest_scan_submitted.value = received


def run_localization(bus, seeds, booted, shutdown, report_file, record_shadow, replay_map_transport=False,
                     replay_localization_cpu=None, replay_fast_results=False, sign_input_directory=None):
    from .localization_schedule import enter_localization_group
    enter_localization_group()
    measurement_imports()
    from curve_async_map import MapWorker
    from integrated_localization import solve_integrated_scan
    from .perception import Pose
    import numpy as np

    if replay_localization_cpu is not None:
        os.sched_setaffinity(0, {replay_localization_cpu})
    if replay_map_transport or replay_fast_results:
        from multiprocessing.connection import wait
    if replay_map_transport:
        from competition_lidar_transport import NotifiedMapWorker
        hardware_free_map = NotifiedMapWorker(solver=solve_integrated_scan)
    else:
        hardware_free_map = MapWorker(solver=solve_integrated_scan, fast_results=replay_fast_results)
    worker = shadow = None
    report = {}
    seed = None
    sign_scan_tap = None
    delays = {"otos": deque(maxlen=100000), "scan": deque(maxlen=20000)}
    consumed = {"otos": 0, "scan": 0}
    supersede_old_scans = os.environ.get("CARLTRON_SUPERSEDE_STALE_SCANS") == "1"
    publish_misses = 0
    motion_anchors = 0
    try:
        hardware_free_map.start()
        booted.set()
        while not seeds.poll(.025):
            if shutdown.is_set():
                return
        seed, pose = seeds.recv()
        worker = make_worker(seed, pose)
        worker.map_worker = hardware_free_map
        worker.defer_busy_scans = True
        worker.publish_motion_anchor = True
        if sign_input_directory is not None:
            from .live_signs import detector_imports
            detector_imports()
            from accepted_lidar_trial import attach
            sign_scan_tap = attach(worker, sign_input_directory, seed, report)
        if record_shadow:
            from control_odometry import ControlOdometryRecorder
            shadow = ControlOdometryRecorder()
            worker.map_observer = shadow.release_map
            shadow.timing.start()

        def receive():
            if (replay_map_transport or replay_fast_results) and hardware_free_map.ready_handle is not None:
                # Queue's receive endpoint has a single reader in this process.
                # An available fit takes priority over a new OTOS event.
                ready = hardware_free_map.ready_handle
                available = wait((ready, bus.events._reader), timeout=.0015)
                if ready in available or not available:
                    return None
            try:
                message = bus.events.get(timeout=.0015)
            except queue.Empty:
                return None
            if message is None:
                worker.stop.set()
                return None
            kind, item, submitted = message
            source = item[0] if kind == "otos" else item["received"]
            if source <= seed:
                return None
            delays[kind].append((time.monotonic()-source)*1000)
            consumed[kind] += 1
            if (kind == "scan" and supersede_old_scans and time.monotonic()-source >= .065
                    and bus.latest_scan_submitted.value > source):
                # A new sweep already entered the same queue. Retain every
                # OTOS factor and the original ordering of the remaining work.
                worker.scans.append(dict(t=source, accepted=False, reason="map-ingress-superseded"))
                return None
            if kind == "otos":
                item = Pose(*item)
                if shadow is not None:
                    shadow.observe(item)
                if item.otos_status_raw & 0x80:
                    return None
            return kind, item, submitted

        def publish(snap):
            nonlocal publish_misses, motion_anchors
            motion_anchors += int("motion_anchor" in snap)
            if not bus.posterior.put((seed, snap, worker.error, worker.latest_accepted_map_fit)):
                publish_misses += 1

        worker.receive_input = receive
        worker.publish_snapshot = publish
        # Exclude the imported modules and startup model from cyclic scans.
        # Newly created filter state still participates in automatic collection.
        gc.collect()
        gc.freeze()
        worker.start()
        worker.thread.join()
    except Exception as exc:
        report["startup_error"] = f"{type(exc).__name__}: {exc}"
    finally:
        if worker is not None and worker.thread.ident is not None:
            report.update(worker.close())
        else:
            hardware_free_map.close()
        if sign_scan_tap is not None:
            sign_scan_tap.close()
        if shadow is not None:
            report["control_odometry_shadow"] = shadow.report()
        report["actuator_authority"] = False
        report["result_fast_path"] = replay_fast_results
        report["control_pose_source"] = "independent competition midpoint filter"
        report["qualification"] = "The motion process qualifies this field reference before combining it with local OTOS for control."
        bus.posterior.put((seed, None, report.get("error") or report.get("startup_error") or "localization ended", None))
        report["direct_transport"] = dict(consumed=consumed, otos_drops=bus.otos_drops.value,
            scan_drops=bus.scan_drops.value, publication_lock_misses=publish_misses,
            published_motion_anchors=motion_anchors,
            source_to_dequeue_ms={k: dict(zip(("median", "p95", "p99", "max"),
                np.percentile(v, (50, 95, 99, 100)).tolist())) for k,v in delays.items() if v})
        report_file.write_text(json.dumps(report), encoding="utf-8")
        seeds.close()


class PosteriorReader:
    """Each consumer can skip old publications without consuming another reader's copy."""
    def __init__(self, bus):
        self.bus = bus
        self.seq = 0
        self.fit = None

    def refresh(self, field):
        self.seq, packet = self.bus.posterior.take(self.seq)
        if packet is not None:
            self.epoch, field.snapshot, field.error, self.fit = packet
        if getattr(self, "epoch", None) != self.bus.seed.value:
            field.snapshot, field.error, self.fit = None, "waiting for localization seed", None


class IndependentEstimator:
    """Mission-side view. The sensor and actuator owner uses its own posterior reader."""
    def __init__(self, report_file, *, record_shadow=False, native_map_clock=False, replay_map_transport=False,
                 replay_localization_cpu=None, replay_fast_results=False, sign_input_directory=None):
        measurement_imports()
        self.ctx = mp.get_context("spawn")
        self.bus = SensorTransport(self.ctx)
        self.report_file = Path(report_file)
        self.record_shadow = record_shadow
        self.native_map_clock = native_map_clock
        self.replay_map_transport = replay_map_transport
        self.replay_localization_cpu = replay_localization_cpu
        self.replay_fast_results = replay_fast_results
        self.sign_input_directory = sign_input_directory
        self.direct_scan_input = False
        self.guard = threading.RLock()
        self.process = None
        self.start_thread = None
        self.control_odometry = None
        self.field = FieldPose(record_failures=True)
        self.reader = PosteriorReader(self.bus)

    def boot(self):
        self.shutdown = self.ctx.Event()
        booted = self.ctx.Event()
        receive, self.send = self.ctx.Pipe(duplex=False)
        import os
        from process_parent_lifetime import owned_child
        self.process = self.ctx.Process(target=owned_child, args=(os.getpid(), run_localization, self.bus, receive, booted,
            self.shutdown, self.report_file, self.record_shadow, self.replay_map_transport,
            self.replay_localization_cpu, self.replay_fast_results, self.sign_input_directory),
            name="competition-localization")
        self.process.start()
        receive.close()
        if not booted.wait(12) or not self.process.is_alive():
            self.close()
            raise RuntimeError("Independent localization failed to start its map solver")

    def start(self, seed, pose):
        with self.guard:
            if self.start_thread is None:
                self.send.send((seed, pose))
                self.bus.seed.value = seed
                self.start_thread = self.process

    @property
    def worker(self):
        return self if self.start_thread is not None else None

    @property
    def latest_accepted_map_fit(self):
        with self.guard:
            self.reader.refresh(self.field)
            return self.reader.fit

    def quality_snapshot(self):
        from curve_shadow import ShadowFusion
        with self.guard:
            self.reader.refresh(self.field)
            if self.field.error:
                return {}
            return ShadowFusion.snapshot_quality(self.field.snapshot, True)

    def sample(self, now, *, blocking=True, allow_otos_travel=False):
        if not self.guard.acquire(blocking=blocking):
            return None
        try:
            self.reader.refresh(self.field)
            if self.process is None or not self.process.is_alive():
                raise ValueError("Localization process unavailable")
            return self.field.sample(now, allow_otos_travel=allow_otos_travel)
        finally:
            self.guard.release()

    def add_otos(self, pose, *, observe=True):
        self.field.history.observe(pose)

    def add_scan(self, scan, start, received, interval):
        if self.direct_scan_input:
            return
        bench_start = getattr(self, "inhibited_bench_start", None)
        if bench_start is not None and any(a <= received-bench_start < a+d
                                          for a,d in ((2., .05), (3., .10), (4., .25))):
            return
        if self.native_map_clock and scan.header_stamp_s > 0 and scan.ros_now_s > 0:
            start = received + (scan.header_stamp_s - scan.ros_now_s)
        self.bus.scan(scan, start, received, interval)

    def _stop(self):
        self.bus.seed.value = float("inf")
        if self.process is None:
            return None
        if self.start_thread is not None and self.process.is_alive():
            # An empty get during shutdown can race the producer's queue feeder.
            # Put a real end marker after the motion owner and its feeder exit.
            try:
                self.bus.events.put(None, timeout=1)
            except queue.Full:
                self.process.terminate()
        self.shutdown.set()
        self.process.join(12)
        self.send.close()
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(2)
            raise RuntimeError("Independent localization did not finish its report")
        if self.process.exitcode or not self.report_file.exists():
            raise RuntimeError(f"Independent localization exited {self.process.exitcode}")
        self.start_thread = self.process = None
        report = json.loads(self.report_file.read_text(encoding="utf-8"))
        report["planner_qualification_failures"] = list(self.field.qualification_failures)
        return report

    def reset(self):
        with self.guard:
            previous_seed = self.bus.seed.value
            report = self._stop()
            if report is not None:
                archive = self.report_file.with_suffix(f".{previous_seed:.9f}.json")
                self.report_file.replace(archive)
            self.field = FieldPose(record_failures=True)
            self.boot()
        return self

    def close(self):
        with self.guard:
            try:
                return self._stop()
            finally:
                self.bus.events.cancel_join_thread()
                self.bus.events.close()
