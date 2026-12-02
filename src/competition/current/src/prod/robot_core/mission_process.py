"""Run the competition mission policy on recorded inputs in its own process."""
from collections import deque
import copy
import gc
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import sys
import threading
import time

from .localization_process import PosteriorReader
from .motion_process import FieldPose, LatestPacket, measurement_imports
from .perception import Pose, RobotPerception, SharedTelemetry, effective_free_race, local_to_display_pose


class MissionPosterior:
    """Read and qualify the same posterior as motion without the parent's lock."""

    def __init__(self, bus):
        self.reader = PosteriorReader(bus)
        self.field = FieldPose()
        self.worker = self

    def start(self, seed, pose, *, open_layout=False):
        # The acquisition process owns the estimator seed.
        return None

    @property
    def open_layout_snapshot(self):
        return (self.field.snapshot or {}).get("open_layout")

    def sample(self, now, *, allow_otos_travel=False):
        self.reader.refresh(self.field)
        return self.field.sample(now, allow_otos_travel=allow_otos_travel)

    def quality_snapshot(self):
        from curve_shadow import ShadowFusion

        self.reader.refresh(self.field)
        if self.field.error:
            return {}
        return ShadowFusion.snapshot_quality(self.field.snapshot, True)


class MissionPolicy(RobotPerception):
    def __init__(self, args, bus, applied):
        self.args = args
        self.shared = SharedTelemetry(args.max_scan_points, Pose(), args.pose_history_s,
                                      args.drive_command_deadman_timeout_s)
        self.shared.sign_timing_log = None
        self.competition_estimator = MissionPosterior(bus)
        self._start_state = dict(enabled=True, drive_logic_allowed=False, reason="waiting_for_mission_inputs")
        self._prior_control_start_t = 0.
        self._bay_navigation = None
        self._parking_navigation = {}
        self.color_analyzer = None
        self.defer_control_telemetry = True
        self.applied = applied
        self.applied_generation = 0
        self.applied_receipt = "", 0., None, 0.
        self.motion_count = 0
        self.motion_gaps = 0
        self.shared.drivebase_applied_motion = lambda: self.applied_receipt[:2]
        self.shared.drivebase_brake_since = self._brake_since

    def _competition_state(self, now=None):
        return self._start_state

    def _brake_since(self, now):
        mode, _, since, observed = self.applied_receipt
        return since if mode == "brake" and 0 <= now - observed <= .040 else None

    def observe(self, observations, motion):
        if observations is not None:
            start, anchor, version, source, initial, diagnostics, inner, hold, lidar, deadman_until = observations
            self._start_state = start
            shared = self.shared
            shared.competition_start = start
            shared.anchor, shared.anchor_version, shared.anchor_source = anchor, version, source
            shared.initial_localization, shared.anchor_diagnostics = initial, diagnostics
            shared.runtime_perception["free_race_inner_config"] = inner
            shared.localization_hold = hold
            shared.collision_supervisor["lidar"] = lidar
            shared.drive_deadman_active_until = deadman_until
        if motion is not None:
            count, samples = motion
            missing = count - self.motion_count
            history = self.competition_estimator.field.history
            if missing > len(samples):
                self.motion_gaps += missing - len(samples)
                history.points.clear()
                history.fault_t = samples[0].t
            if missing > 0:
                received = samples[-missing:]
                self.shared.update_otos_batch(received)
                for sample in received:
                    history.observe(sample)
                self.motion_count = count
        self.applied_generation, receipt = self.applied.take(self.applied_generation)
        if receipt is not None:
            self.applied_receipt = receipt


def run_mission(args, bus, applied, trial, inputs, display, quit_event, ready, report):
    measurement_imports()
    from field_timing_observer import identify

    sys.setswitchinterval(.0005)
    policy = MissionPolicy(args, bus, applied)
    shared = policy.shared
    transport_misses = 0

    def publish(plan, reference):
        nonlocal transport_misses
        transport_misses += not trial.publish_direct_plan(shared, plan, reference)

    shared._observe_authority_plan = publish
    identify("navigation", os.getpid(), threading.get_native_id())
    gc.collect()
    gc.freeze()
    input_generation = motion_generation = 0
    last_display = 0.
    rows = deque(maxlen=12000)
    parent = mp.parent_process()
    period = .020
    deadline = time.monotonic()
    errors = 0
    skipped = 0
    ready.set()

    try:
        while not quit_event.is_set() and parent.is_alive():
            began = time.monotonic()
            if not trial.planner_stall.is_set():
                cpu_started = time.thread_time()
                input_generation, observations = inputs.take(input_generation)
                motion_generation, pose = trial.mission_otos.take(motion_generation)
                policy.observe(observations, pose)
                try:
                    policy.update_control_preview()
                except Exception:
                    # The caller detects a failed policy, and motion only sees
                    # the explicit stop or expiry of its last usable decision.
                    errors += 1
                    shared.update_competition_wait_command("mission_process_error", time.monotonic(), brake=True)
                    raise
                ended = time.monotonic()
                command = shared.drive_command_preview
                rows.append((began, ended, time.thread_time() - cpu_started, command.get("t"),
                             command.get("published_t"), command.get("source"), command.get("reason"),
                             deadline, policy.shared.otos.t, input_generation))
                if ended - last_display >= .10:
                    last_display = ended
                    display.put((shared.smart_parking, shared.unpark, shared.race_timing, command))

            deadline += period
            now = time.monotonic()
            if deadline <= now:
                missed = math.floor((now - deadline) / period) + 1
                skipped += missed
                deadline += missed * period
            quit_event.wait(max(0., deadline - now))
    finally:
        report.write_text(json.dumps(dict(
            pid=os.getpid(), tid=threading.get_native_id(), errors=errors,
            rate_hz=50, skipped_releases=skipped, publication_misses=transport_misses,
            motion_samples=policy.motion_count, missing_motion_samples=policy.motion_gaps,
            columns=["start_s", "end_s", "thread_cpu_s", "command_source_s", "command_published_s",
                     "source", "reason", "scheduled_s", "otos_source_s", "input_generation"],
            rows=list(rows))), encoding="utf-8")


class ReplayMissionProcess:
    """Bridge recorded competition startup, perception and web status to the owner."""

    def __init__(self, perception, motion, trial, output):
        self.perception = perception
        estimator = perception.competition_estimator
        args = perception.args
        if args.enable_drive_control or not args.lab_virtual_obstacles or not trial.direct:
            raise ValueError("Separate mission replay requires a preloaded course, direct safety and memory outputs")
        ctx = mp.get_context("spawn")
        self.inputs = LatestPacket(ctx, 16384, staged=True)
        self.display = LatestPacket(ctx, 32768, staged=True)
        trial.mission_otos = LatestPacket(ctx, 4096, staged=True)
        self.quit = ctx.Event()
        self.ready = ctx.Event()
        self.bridge_failed = False
        self.process = ctx.Process(target=run_mission, name="competition-mission",
            args=(args, estimator.bus, motion.applied, trial, self.inputs, self.display,
                  self.quit, self.ready, output / "mission-loop.json"))
        self.bridge = threading.Thread(target=self._bridge, name="recorded-mission-inputs", daemon=True)

    def start(self):
        self.process.start()
        if not self.ready.wait(12) or not self.process.is_alive():
            self.stop()
            raise RuntimeError("Separate mission process failed to start")
        self.bridge.start()

    def stop(self):
        self.quit.set()
        if self.bridge.ident is not None:
            self.bridge.join(2)
        self.process.join(3)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(2)

    @property
    def errors(self):
        return int(self.bridge_failed or self.process.exitcode not in (None, 0))

    def _bridge(self):
        perception = self.perception
        shared = perception.shared
        estimator = perception.competition_estimator
        generation = 0
        try:
            while not self.quit.wait(.010) and self.process.is_alive():
                # The legacy acquisition path advances startup, including the
                # initialization reset. Motion and mission read the same seed.
                start = perception._competition_state()
                with shared.lock:
                    initial = dict(shared.initial_localization)
                    pose, anchor = shared.otos, shared.anchor
                    observations = (start, anchor, shared.anchor_version, shared.anchor_source, initial,
                        dict(shared.anchor_diagnostics), copy.copy(shared.runtime_perception.get("free_race_inner_config", {})),
                        dict(shared.localization_hold), dict(shared.collision_supervisor.get("lidar", {})),
                        math.inf if shared.terminal_control_fd is not None else shared.drive_deadman_active_until)
                if (start.get("drive_logic_allowed") and pose.t > 0.
                        and (initial.get("enabled") is False or initial.get("status") == "locked")):
                    estimator.start(pose.t, local_to_display_pose(pose, anchor),
                                    open_layout=perception.args.free_race_lookahead_layout
                                    and effective_free_race(perception.args, initial))
                self.inputs.put(observations)
                generation, result = self.display.take(generation)
                if result is not None:
                    with shared.lock:
                        shared.smart_parking, shared.unpark, shared.race_timing, shared.drive_command_preview = result
        except Exception:
            self.bridge_failed = True
            self.quit.set()
            raise
