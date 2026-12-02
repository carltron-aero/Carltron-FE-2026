"""Adapt the measured v98 estimator to competition coordinates and sensor input."""

import json
import math
import os
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace


def make_worker(seed, pose, map_observer=None, *, open_layout=False, startup_layout=(), native_worker=None,
                gyro_lidar_trial=False, otos_recovery_trial=False, obstacle_alignment=False):
    """Construct the competition filter with the same calibration in either process."""
    root = Path(__file__).resolve().parents[3]
    for folder in (root / "tools" / "measurement", root / "tools" / "localization"):
        if str(folder) not in sys.path:
            sys.path.insert(0, str(folder))
    from integrated_localization import MidpointParkingFusion

    profiles = root / "tools" / "measurement" / "profiles"
    calibration = json.loads((profiles / "lidar-frozen-curve-v51.json").read_text(encoding="utf-8"))
    profile = json.loads((profiles / "curve-fusion-v52.json").read_text(encoding="utf-8"))["parameters"]
    worker = MidpointParkingFusion(
        SimpleNamespace(t=seed), (pose.x + 1.5, pose.y + 1.5, math.radians(pose.h)),
        initial_pose_source="competition_onboard_start", calibration=calibration,
        profile=profile, output_log_period_s=.04, map_observer=map_observer,
        travel_authority=obstacle_alignment or os.environ.get("CARLTRON_SURVEY_TRAVEL_ALIGNMENT") == "1",
        planar_drift=obstacle_alignment or os.environ.get("CARLTRON_SURVEY_PLANAR_DRIFT") == "1",
        persistent_support=obstacle_alignment or os.environ.get("CARLTRON_SURVEY_PERSISTENT_SUPPORT") == "1",
        obstacle_translation_agreement=obstacle_alignment and os.environ.get("CARLTRON_OBSTACLE_MAP_DISAGREEMENT") == "1",
    )
    if gyro_lidar_trial or otos_recovery_trial:
        from curve_translation_quality import GYRO_LIDAR_TRIAL_MAP_AGE_S
        worker.translation_quality.translation_disabled = gyro_lidar_trial
        worker.translation_quality.adaptive_recovery = otos_recovery_trial
        worker.translation_quality.bridge_received_age_limit_s = GYRO_LIDAR_TRIAL_MAP_AGE_S
    if open_layout == 'native':
        if native_worker is None:
            from .open_discovery_process import NativeOpenWorker
            native_worker = NativeOpenWorker()
        native_worker.seed(calibration['parameters'], pose, startup_layout)
        worker.native_open = native_worker
    elif open_layout:
        from .open_layout import LayoutEvidence
        worker.open_layout = LayoutEvidence()
    return worker


class CompetitionEstimator:
    def __init__(self, *, record_control_odometry=False, motion_control=False):
        self.worker = None
        self.start_thread = None
        self.error = None
        self.ready = threading.Event()
        self.stop_requested = threading.Event()
        self.report = None
        self.record_control_odometry = record_control_odometry
        self.motion_control = motion_control
        self.control_odometry = None

    def start(self, seed, pose, *, open_layout=False):
        if self.start_thread is None:
            self.start_thread = threading.Thread(target=self._start, args=(seed, pose, open_layout), daemon=True,
                                                 name="CompetitionEstimatorStart")
            self.start_thread.start()

    def _start(self, seed, pose, open_layout):
        try:
            worker = make_worker(seed, pose, open_layout=open_layout)
            if self.record_control_odometry:
                from control_odometry import ControlOdometryRecorder
                self.control_odometry = ControlOdometryRecorder()
                worker.map_observer = self.control_odometry.release_map
            if self.motion_control:
                from motion_feedback import MotionHistory
                worker.motion_history = MotionHistory()
            worker.start()
            if self.control_odometry is not None:
                self.control_odometry.timing.start()
            self.worker = worker
        except (OSError, ImportError, RuntimeError, ValueError) as exc:
            self.error = f"{type(exc).__name__}: {exc}"
        finally:
            self.ready.set()
        if self.worker is not None:
            # Linux delivers the numeric child's parent-death signal when its
            # creating thread exits, even if the competition process is alive.
            self.stop_requested.wait()
            try:
                self.report = self.worker.close()
            finally:
                self.worker = None

    def add_otos(self, sample, *, observe=True):
        worker = self.worker
        if worker is not None:
            if self.motion_control:
                worker.motion_history.observe(sample)
            if not (sample.otos_status_raw & 0x80):
                worker.otos(sample)
            if observe and self.control_odometry is not None:
                self.control_odometry.observe(sample)

    def add_scan(self, scan, acquired_start, received, beam_interval):
        bench_start = getattr(self, "inhibited_bench_start", None)
        if bench_start is not None:
            elapsed = received - bench_start
            if any(start <= elapsed < start+hold for start, hold in ((2., .05), (3., .10), (4., .25))):
                return
        if self.worker is not None:
            self.worker.push("scan", dict(
                received=received, stamp=acquired_start, ros_now=received,
                angle_min=scan.angle_min, angle_increment=scan.angle_increment,
                time_increment=beam_interval, range_min=scan.range_min,
                range_max=scan.range_max, ranges=tuple(scan.ranges),
            ))

    def sample(self, now=None, *, blocking=True, allow_otos_travel=False):
        worker = self.worker
        if worker is None:
            raise ValueError(self.error or "estimator starting")
        sample = worker.control_sample(time.monotonic() if now is None else now,
                                       blocking=blocking, allow_otos_travel=allow_otos_travel)
        if sample is None:
            return None
        sample.x -= 1.5
        sample.y -= 1.5
        return sample

    def reset(self):
        self.close()
        return type(self)(record_control_odometry=self.record_control_odometry, motion_control=self.motion_control)

    def close(self):
        if self.start_thread is not None:
            self.stop_requested.set()
            self.start_thread.join(timeout=16)
            if self.start_thread.is_alive():
                return {"shutdown_error": "Competition estimator worker did not stop"}
        if self.report is not None:
            if self.control_odometry is not None:
                self.report['control_odometry_shadow'] = self.control_odometry.report()
            self.report["actuator_authority"] = True
            self.report["qualification"] = "Competition runtime used estimator output only after source qualification."
            return self.report
        return {"startup_error": self.error} if self.error else None
