"""Separate Pi motion and mission scheduling, with one owner of the PWM device."""
from collections import deque
from dataclasses import replace
import gc
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import pickle
import queue
import sys
import threading
import time
from types import SimpleNamespace

from .competition_parking import final_arc_otos_qualified, usable_bay_otos
from .optical_veto import veto_command
from .parking_control import BAY_PULLOUT_MAX_MPS
from .perception import RobotPerception


OPEN_OTOS_HANDOFF_S = .060
BAY_PLAN_POWER_MAX_AGE_S = .060
BAY_PLAN_COAST_MAX_AGE_S = .100


def measurement_imports():
    root = Path(__file__).resolve().parents[3] / "tools"
    for folder in (root / "measurement", root / "localization"):
        if str(folder) not in sys.path:
            sys.path.insert(0, str(folder))


class LatestPacket:
    """One trusted local publisher. Copy bytes under a short lock, decode outside it."""
    def __init__(self, ctx, capacity, *, staged=False):
        self.buffers = tuple(ctx.RawArray("B", capacity) for _ in range(2 if staged else 1))
        self.staged = staged
        self.size = ctx.RawValue("I")
        self.seq = ctx.RawValue("Q")
        self.lock = ctx.Lock()

    def put(self, message, timing=None):
        mark = timing.append if timing is not None else None
        if mark:
            mark(time.monotonic())
        data = pickle.dumps(message, protocol=5)
        if mark:
            mark(time.monotonic())
        generation = self.seq.value + 1
        buffer = self.buffers[generation % len(self.buffers)]
        if len(data) > len(buffer):
            raise ValueError("motion mailbox capacity exceeded")
        if self.staged:
            # The reader copies only the committed slot and holds the lock
            # through that copy. Only this producer can advance the generation.
            memoryview(buffer).cast("B")[:len(data)] = data
        if mark:
            mark(time.monotonic())
        acquired = self.lock.acquire(False) if self.staged else self.lock.acquire(timeout=.003)
        if mark:
            mark(time.monotonic())
        if not acquired:
            return False
        try:
            if not self.staged:
                # Keep this short copy inside the interpreter. A foreign call
                # can yield the GIL while this process owns the packet lock.
                memoryview(buffer).cast("B")[:len(data)] = data
            self.size.value = len(data)
            self.seq.value = generation
        finally:
            self.lock.release()
        return True

    def take(self, previous, *, status=None):
        if not self.lock.acquire(False):
            if status is not None:
                status.append("lock_busy")
            return previous, None
        try:
            seq = self.seq.value
            if seq == previous or not seq:
                if status is not None:
                    status.append("unchanged")
                return previous, None
            buffer = self.buffers[seq % len(self.buffers)]
            data = bytes(memoryview(buffer).cast("B")[:self.size.value])
        finally:
            self.lock.release()
        if status is not None:
            status.append("fresh")
        return seq, pickle.loads(data)


def stopped(reason, prior=None):
    # Preserve a fixed parking arc's steering on a temporary localization hold.
    cmd = dict(prior or {})
    parking = cmd.get("smart_parking") or {}
    keep = parking.get("state") in ("parking_entry", "parking_final")
    steer = cmd.get("steering_norm", 0.) if keep else 0.
    cmd.update(actuation_allowed=False, reason=reason, brake=True, neutral_stop=False,
               terminal_idle=False, brake_level=1., brake_preserve_steering=keep,
               target_speed_mps=0., raw_target_speed_mps=0., direct_drive_power=None,
               steering_norm=steer, steering_deg=cmd.get("steering_deg", 0.) if keep else 0.)
    return cmd


def corner_forward_speed(velocity, displacement, yaw_rate_dps):
    """Blend qualified displacement over a turn while bounding the correction."""
    if not all(map(math.isfinite, (velocity, displacement, yaw_rate_dps))):
        return velocity
    weight = max(0., min(1., (abs(yaw_rate_dps)-45.)/60.))
    weight = weight**2 * (3.-2.*weight)
    correction = max(-.055, min(.055, .8*(displacement-velocity)))
    return velocity+weight*correction


class FieldPose:
    def __init__(self, *, record_failures=False, otos_handoff_s=0.):
        from curve_shadow import ShadowFusion
        from motion_feedback import MotionHistory
        self.qualify = ShadowFusion.qualified_pose
        self.history = MotionHistory(handoff_s=otos_handoff_s)
        self.snapshot = None
        self.error = None
        self.control_odometry = None
        self.qualification_failures = deque(maxlen=256) if record_failures else None

    def sample(self, now, *, blocking=True, allow_otos_travel=False, obstacle_bridge=False):
        snap = self.history.extend(self.snapshot, now)
        pose = self.qualify(snap, self.error, now, False, allow_otos_travel, self.qualification_failures,
                            obstacle_bridge=obstacle_bridge)
        pose.pending_otos_handoff = snap.get("pending_otos_handoff", False)
        pose.motion_sampled_s = time.monotonic()
        pose.x -= 1.5
        pose.y -= 1.5
        pose.h = math.degrees(pose.h)
        pose.vh = math.degrees(pose.vh)
        return pose


class MotionView:
    _otos_travel_clearance = RobotPerception._otos_travel_clearance

    def __init__(self, args, mailbox, localization_bus=None, optical=None, terminal=None):
        self.args, self.mailbox = args, mailbox
        self.localization_bus = localization_bus
        self.posterior_reader = None
        if localization_bus is not None:
            from .localization_process import PosteriorReader
            self.posterior_reader = PosteriorReader(localization_bus)
        adaptive_otos = (getattr(args, "open_release_profile", False)
                         or getattr(args, "lab_open_otos_recovery", False))
        self.competition_estimator = FieldPose(otos_handoff_s=OPEN_OTOS_HANDOFF_S if adaptive_otos else 0.)
        self.shared = self
        self.otos = SimpleNamespace(t=0., vh=0.)
        self.navigation_steering_reference = None
        self.wire_reference = None
        self._otos_travel_near_field = None
        self.seq = self.stop_seq = 0
        self.frame = {}
        self.last_cmd = None
        self.position_speed_feedback = os.environ.get("CARLTRON_SURVEY_OTOS_POSITION_SPEED") == "1"
        self.corner_speed_feedback = getattr(args, "lab_open_corner_speed_feedback", False)
        self.drivebase_applied_motion = None
        self.cached_led = self.lidar_timing = {}
        self.start_ready_until = None
        self.optical = optical
        self.optical_seq = 0
        self.optical_status = (0., False)
        self.terminal = terminal
        self.replay_authority = None
        self.direct_authority = None
        self.local_authority = None
        self.last_gap_steering = None
        self.otos_gap_at = -math.inf

    def fast_navigation_steering(self, reference, now, command=None):
        result = RobotPerception.fast_navigation_steering(self, reference, now, command)
        if not command or not command.get("locked_obstacle_route"):
            self.last_gap_steering = None
            return result
        if result["steering_tracking"] == "fast" and abs(result["steering_norm"]) <= .20:
            self.last_gap_steering = now, result
        elif result["steering_tracking"] == "pose_unqualified":
            return self.coast_after_otos_gap(now, command, result)
        else:
            self.last_gap_steering = None
        return result

    def coast_after_otos_gap(self, now, command, rejected):
        """Keep the last checked straight steering for a short loss of translation."""
        if (self.last_gap_steering is None or command.get("target_speed_mps", 0.) > 1.
                or getattr(self.competition_estimator, "error", None) or
                rejected.get("steering_tracking_rejection") not in (
                    "Fusion covariance exceeds pilot bound", "otos_translation_bridge_map_stale")):
            return rejected
        stamp, checked = self.last_gap_steering
        elapsed = now-stamp
        map_age = checked.get("steering_tracking_map_age_s")
        health = (self.competition_estimator.snapshot or {}).get("translation_quality") or {}
        source = self.otos
        if (not 0 <= elapsed <= OPEN_OTOS_HANDOFF_S or map_age is None or map_age+elapsed >= .30
                or not 0 <= now-self.otos_gap_at <= OPEN_OTOS_HANDOFF_S
                or health.get("state") != "bridging" or health.get("reasons") not in ([], ["otos_sample_gap"])
                or not 0 <= now-source.t <= .040 or source.otos_status_raw & 0xC2
                or not math.isfinite(source.vh) or abs(source.vh) > 30.):
            return rejected
        clearance = self._otos_travel_clearance(now)
        if clearance["steering_tracking_near_field_reason"] != "clear":
            return rejected
        return dict(checked, **clearance, steering_tracking="otos_gap_coast",
                    steering_tracking_rejection=rejected["steering_tracking_rejection"],
                    steering_tracking_map_age_s=map_age+elapsed)

    def veto_reason(self, now):
        if self.replay_authority is not None and self.replay_authority.stop.is_set():
            return "replay_independent_stop"
        if self.terminal is not None:
            try:
                os.read(self.terminal, 1)
            except BlockingIOError:
                pass
            except OSError:
                return "foreground_supervisor_closed"
            else:
                return "foreground_supervisor_closed"
        if self.optical is not None:
            self.optical_seq, status = self.optical.take(self.optical_seq)
            if status is not None:
                self.optical_status = status
            deadline, danger = self.optical_status
            if danger:
                return "external_optical_clearance"
            if self.args.external_optical_require_fresh and now > deadline:
                return "external_optical_pose_stale"
        permission = getattr(self.direct_authority, "physical_permission", None)
        if permission is not None and not now < permission.deadline():
            return "physical_start_permission"
        if (self.direct_authority is not None
                and self.direct_authority.pending_stop.value > self.frame.get("source_stop_seq", 0)):
            return "planner_stop_pending"
        return ""

    def bay_otos_rejection(self, command, pose, now):
        target = command["target_speed_mps"]
        if (not getattr(self.args, "competition_live_obstacles", False) or command.get("source") != "unpark"
                or not -.10 <= target <= BAY_PULLOUT_MAX_MPS or command.get("direct_drive_power") is not None):
            return "bay_command_out_of_bounds"
        if not usable_bay_otos(pose, now):
            return "bay_live_otos_unusable"
        epoch, stamp, x, y, heading = command["bay_otos"]
        if self.competition_estimator.history.fault_t > epoch:
            return "bay_otos_epoch_fault"
        if (not math.hypot(pose.x-x, pose.y-y) <= .024
                or not abs(math.remainder(pose.h-heading, 360.)) <= 9.):
            return "bay_otos_motion_disagrees"
        age = now-stamp
        if 0 <= age <= BAY_PLAN_POWER_MAX_AGE_S:
            return ""
        if target > 0. and BAY_PLAN_POWER_MAX_AGE_S < age <= BAY_PLAN_COAST_MAX_AGE_S:
            return "bay_plan_delayed"
        return "bay_plan_pose_stale"

    def drive_command_for_actuation(self, args=None):
        # RobotPerception's tracking law calls shared.drive_command_for_actuation(args)
        # once for the authorized command before projecting onto its fixed reference.
        if args is not None:
            return dict(self.frame["command"])
        if self.local_authority is None:
            self.seq, fresh = self.mailbox.take(self.seq)
        else:
            fresh = self.local_authority.frame()
            self.seq += fresh is not None
        if fresh is not None:
            self.frame = fresh
            reference = fresh["reference"]
            if reference is not None and isinstance(reference[1], bytes):
                if self.wire_reference != reference:
                    self.navigation_steering_reference = (reference[0], pickle.loads(reference[1]))
                self.wire_reference = reference
            else:
                self.navigation_steering_reference = reference
                self.wire_reference = None
            if self.posterior_reader is None:
                self.competition_estimator.snapshot, self.competition_estimator.error = fresh["estimator"]
            self._otos_travel_near_field = fresh["clearance"]
            self.cached_led, self.lidar_timing = fresh["led"]
        if self.posterior_reader is not None:
            self.posterior_reader.refresh(self.competition_estimator)
        # The sensor thread may publish during this tick. Check the same pose
        # against a time sampled after taking it, including on the final arc.
        live_otos = self.otos
        now = time.monotonic()
        f = self.frame
        reason = self.veto_reason(now)
        if reason:
            return veto_command(stopped(reason, self.last_cmd), reason)
        if not f or now < f["issued"] or now > f["valid_until"]:
            return self.command_timing(stopped("mission_command_expired", self.last_cmd), now)
        if f["stop_seq"] != self.stop_seq:
            self.stop_seq = f["stop_seq"]
            return dict(f["last_stop"])
        cmd = f["command"]
        if cmd.get("actuation_allowed") and "plan_deadline" in f and now > f["plan_deadline"]:
            return stopped("mission_plan_expired", self.last_cmd)
        if (cmd.get("actuation_allowed") and cmd.get("source") == "open_transfer"
                and (not getattr(self.args, "lab_open_campaign", None)
                     or not 0. <= now-cmd.get("transfer_scan_t", 0.) < .17)):
            return stopped("open_transfer_lidar_expired", self.last_cmd)
        if cmd.get("actuation_allowed") and "bay_otos" in cmd:
            rejection = self.bay_otos_rejection(cmd, live_otos, now)
            if rejection == "bay_plan_delayed":
                # The live odometry agrees, but the reviewed arc is too old to power.
                self.last_cmd = dict(cmd, localization_coast=True, steering_tracking_rejection=rejection)
                return self.command_timing(self.last_cmd, now)
            if rejection:
                cmd = stopped("bay_launch_otos_unqualified", cmd)
                cmd["steering_tracking_rejection"] = rejection
                return self.command_timing(cmd, now)
        elif cmd.get("actuation_allowed") and "parking_final_otos" in cmd:
            stamp = cmd["parking_final_otos"]
            checked_t, x, y, heading = stamp[4:]
            if not (getattr(self.args, "competition_live_obstacles", False)
                    and cmd.get("source") == "smart_parking"
                    and (cmd.get("smart_parking") or {}).get("state") == "parking_final"
                    and -.15 <= cmd.get("target_speed_mps", 0.) < 0.
                    and final_arc_otos_qualified(live_otos, now, self.competition_estimator.history.fault_t, stamp[:4])
                    and 0 <= now - checked_t <= BAY_PLAN_POWER_MAX_AGE_S
                    and math.hypot(live_otos.x - x, live_otos.y - y) <= .016
                    and abs(math.remainder(live_otos.h - heading, 360.)) <= 9.):
                return stopped("parking_final_otos_unqualified", cmd)
        elif cmd.get("actuation_allowed") and not (
            self.navigation_steering_reference and cmd.get("source") in ("navigation", "unpark")
            and cmd.get("reason") == "ok" and not cmd.get("allow_reverse")
            and not cmd.get("brake") and cmd.get("target_speed_mps", 0.) > 0.
        ):
            try:
                # The local sensor may have failed since the last mission decision.
                parking = cmd.get("smart_parking") or {}
                arc = (parking.get("state") in ("parking_entry", "parking_final")
                       and cmd.get("reason") == "ok" and cmd.get("target_speed_mps", 0.) < 0.
                       and cmd.get("steering_norm"))
                pose = self.competition_estimator.sample(now, allow_otos_travel=bool(
                    self.args.navigation_otos_travel_fallback and arc))
                if cmd.get("source") == "open_transfer" and pose.map_age_s >= .20:
                    return stopped("open_transfer_map_expired", cmd)
                if arc and pose.otos_travel_mode and pose.otos_map_travel_m > .10:
                    raise ValueError("parking arc OTOS travel budget exhausted")
            except ValueError as exc:
                return stopped(str(exc), cmd)
        self.last_cmd = RobotPerception.drive_command_for_actuation(self)
        return self.command_timing(self.last_cmd, now)

    def command_timing(self, command, now):
        frame = self.frame
        command["mission_generation"] = self.seq
        command["mission_transfer_age_ms"] = (now-frame["issued"])*1000 if frame else None
        sampled = frame.get("safety_sampled") if frame else None
        if sampled is not None:
            command["mission_safety_snapshot_age_ms"] = (now-sampled)*1000
            command["mission_lease_remaining_ms"] = (frame["valid_until"]-now)*1000
        return command

    def update_otos(self, pose):
        gap = pose.t-self.otos.t
        if .025 < gap <= OPEN_OTOS_HANDOFF_S:
            self.otos_gap_at = pose.t
        if pose.otos_status_raw & 0xC2:
            self.otos_gap_at = -math.inf
        if self.direct_authority is not None:
            self.direct_authority.publish_otos(pose)
        if self.localization_bus is not None:
            self.localization_bus.otos(pose)
        self.competition_estimator.history.observe(pose)
        self.otos = pose
        if self.direct_authority is not None:
            self.direct_authority.publish_mission_otos(pose)

    def drive_feedback_pose(self, pose):
        estimator = self.competition_estimator
        command = self.last_cmd or {}
        if ("bay_otos" in command and command.get("actuation_allowed") and
                self.bay_otos_rejection(command, pose, time.monotonic()) in ("", "bay_plan_delayed")):
            feedback = replace(pose)
            feedback.speed_source = "bay_otos_forward"
            return feedback
        snap = estimator.snapshot
        if not snap or estimator.error or pose.otos_status_raw & 0x80:
            return None
        health = snap.get("translation_quality") or {}
        translation_acknowledged = health.get("translation_used") and snap["last_source"] >= estimator.history.fault_t
        if estimator.history.points and translation_acknowledged:
            if ((self.position_speed_feedback or (self.corner_speed_feedback and abs(pose.vh)>45.))
                    and command.get("source") == "navigation"
                    and command.get("actuation_allowed") and not command.get("brake")
                    and (command.get("target_speed_mps") or 0.) >= .40):
                speed = estimator.history.forward_speed(pose)
                if speed is not None:
                    heading = math.radians(pose.h)
                    c, s = math.cos(heading), math.sin(heading)
                    if self.corner_speed_feedback:
                        speed = corner_forward_speed(pose.vx*c+pose.vy*s, speed, pose.vh)
                    feedback = replace(pose, vx=speed*c, vy=speed*s)
                    feedback.speed_source = "otos_corner_blend" if self.corner_speed_feedback else "otos_position_forward"
                    return feedback
            return pose
        bridging = health.get("state") == "bridging"
        pending = getattr(estimator.history, "soft_handoff", False)
        if health.get("map_backed_translation") and (bridging or translation_acknowledged or pending):
            try:
                state = estimator.sample(time.monotonic())
            except ValueError:
                return None
            # Fusion can recover before the local raw propagation window.
            # Use its qualified velocity until local OTOS is usable again.
            if state.map_age_s >= .20:
                return None
            state.speed_source = ("gyro_lidar_forward" if bridging or getattr(state, "pending_otos_handoff", False)
                                  else "fused_forward")
            return state
        return None

    def cached_payload(self):
        if self.start_ready_until is not None:
            now = time.monotonic()
            permission = self.direct_authority.physical_permission
            if now < permission.deadline():
                state = "active"
            elif now < self.start_ready_until.value:
                state = "ready_for_start"
            else:
                state = "preparing"
            return {"competition_start": {"state": state}}
        return self.cached_led

    def timing_snapshot(self):
        return self.lidar_timing

    # The parent publishes the original trace and full telemetry on receipt.
    def update_drive_actuation_status(self, *args, **kwargs):
        pass

    update_drivebase_telemetry = update_drive_actuation_status
    record_timing = update_drive_actuation_status


class MemoryOutputs:
    """No device handles. The ordinary DriveBase controller and writer run against this sink."""
    PWM1_PATH, PWM2_PATH, PWM3_PATH = "led", "reverse", "forward"

    def __init__(self):
        self.steering = None

    def set_steering_angle(self, angle):
        changed = angle != self.steering
        self.steering = angle
        return changed

    def unused(self, *args, **kwargs):
        pass

    setup_pwm_servo = setup_pwm_led = setup_pwm_drive = cleanup_pwm_servo = unused
    set_drive = set_drive_brake = set_led = brake = coast = write = start = stop = unused


class RawHistory:
    def __init__(self, channel):
        self.channel = channel
        self.drops = self.pending = 0

    def submit(self, record):
        item = dict(record, dropped_status_bits=self.pending)
        try:
            self.channel.put_nowait(item)
        except queue.Full:
            self.pending |= record["status"] & 0xc2
            self.drops += 1
        else:
            self.pending = 0


def run_motion(args, mailbox, applied, raw, traces, shutdown, heartbeat, shutdown_report, replay=None,
               localization_bus=None, optical=None, terminal_fd=None, control_cpu=None, replay_authority=None,
               direct_authority=None, start_ready_until=None):
    from perception_web_test import DriveControlThread, OTOSThread
    measurement_imports()
    sys.setswitchinterval(.0005)
    drive_enabled = args.enable_drive_control
    if replay is not None and drive_enabled:
        raise ValueError("Recorded input requires memory outputs")
    shared_interpreter = args.lab_motion_shared_interpreter
    if shared_interpreter and drive_enabled:
        raise ValueError("Shared-interpreter timing rehearsal requires memory outputs")
    if control_cpu is not None:
        os.sched_setaffinity(0, {control_cpu})
    terminal = terminal_fd.detach() if terminal_fd is not None else None
    if direct_authority is not None and replay is None:
        if args.official_run or getattr(args, "lab_open_campaign", None):
            if direct_authority.physical_permission is None or args.deadman_source != "physical":
                raise ValueError("Official direct control requires the independent physical start gate")
        elif terminal is None or optical is None:
            raise ValueError("Supervised direct safety requires independent terminal and optical vetoes")
    view = MotionView(args, mailbox, localization_bus, optical, terminal)
    view.direct_authority = direct_authority
    view.start_ready_until = start_ready_until
    if replay_authority is not None:
        if replay is None:
            raise ValueError("Experimental command authority requires recorded inputs")
        from .command_authority import Evaluator
        view.replay_authority = replay_authority
        if replay_authority.mode == "local":
            view.local_authority = Evaluator(args, replay_authority, view)
    drive = DriveControlThread(args, view)
    drive.simulated_io = None if drive_enabled else MemoryOutputs()
    drive.remote_log_queue = traces
    history = RawHistory(raw)
    reader = OTOSThread(args, view, drive, history)
    if replay is not None:
        reader.thread = threading.Thread(target=replay.feed, args=(reader,), name="recorded-otos", daemon=True)
    parent = None if shared_interpreter else mp.parent_process()
    # Exclude the static import graph from later full collections in the owner.
    if not shared_interpreter:
        from . import drivebase
        gc.collect()
        gc.freeze()
    slow_collections = deque(maxlen=128)
    collection_start = 0.
    def measure_collection(phase, info):
        nonlocal collection_start
        stamp = time.monotonic()
        if phase == "start":
            collection_start = stamp
        elif collection_start and stamp-collection_start > .002:
            slow_collections.append((collection_start, stamp, info["generation"]))
    gc.callbacks.append(measure_collection)
    reader.start()
    drive.thread.start()
    try:
        while not shutdown.wait(.01) and (parent is None or parent.is_alive()):
            if not drive.thread.is_alive() or not reader.thread.is_alive():
                raise RuntimeError("motion IO thread exited")
            if drive.telemetry_command:
                heartbeat.value = drive.telemetry_command[0]
            if drive.db is not None:
                if drive.telemetry_command and not drive.db.control_threads_alive():
                    raise RuntimeError("DriveBase control or actuator writer exited")
                applied.put((*drive.db.applied_motion_and_brake_since(), time.monotonic()))
    finally:
        shutdown_started = time.monotonic()
        drive.stop()
        drive_stopped = time.monotonic()
        reader.stop()
        reader_stopped = time.monotonic()
        if terminal is not None:
            os.close(terminal)
        gc.callbacks.remove(measure_collection)
        # Leave disk writes to the parent so recording I/O cannot hold up the motion owner at shutdown.
        shutdown_report.put(dict(simulated_outputs=not drive_enabled, sensor_drops=history.drops,
            shared_interpreter=shared_interpreter, slow_collections=list(slow_collections),
            trace_drops=drive.drive_log_dropped_rows, received_generation=view.seq,
            terminal_supervisor=terminal is not None, optical_source_updates=view.optical_seq,
            optical_pose_seen=view.optical_status[0] > 0,
            last_control_tick=heartbeat.value,
            shutdown_drive_ms=(drive_stopped-shutdown_started)*1000.,
            shutdown_reader_ms=(reader_stopped-drive_stopped)*1000.))


def run_optical_source(args, mailbox, shutdown):
    from .optical_veto import OpticalVeto
    veto = OpticalVeto(args.external_optical_url, args.external_optical_key_file,
                       args.external_optical_require_fresh)
    try:
        veto.start()
        last = None
        parent = mp.parent_process()
        while not shutdown.wait(.005) and parent.is_alive():
            status = veto.status
            if status != last and mailbox.put(status):
                last = status
    finally:
        veto.stop()


class CompetitionMotion:
    READY_LED_STABLE_S = 2.0

    def __init__(self, args, perception, logger, raw_capture, optical_veto, *, replay=None):
        ctx = mp.get_context("spawn")
        if replay is not None and args.enable_drive_control:
            raise ValueError("Recorded input requires memory outputs")
        self.replay = replay
        self.args, self.perception, self.logger = args, perception, logger
        requested_cpu = os.getenv("CARLTRON_CONTROL_CPU")
        self.control_cpu = None if requested_cpu is None else int(requested_cpu)
        if self.control_cpu is not None:
            # Validate the placement before spawning the actuator owner. Its
            # siblings inherit the launcher affinity and keep doing background work there.
            inherited = os.sched_getaffinity(0)
            os.sched_setaffinity(0, {self.control_cpu})
            os.sched_setaffinity(0, inherited)
        self.raw_capture = raw_capture
        self.mailbox = LatestPacket(ctx, 512*1024, staged=True)
        self.applied = LatestPacket(ctx, 256)
        self.raw, self.traces = ctx.Queue(2048), ctx.Queue(512)
        self.shutdown = ctx.Event()
        self.heartbeat = ctx.RawValue("d")
        physical_start = getattr(args, "official_run", False) or getattr(args, "lab_maintained_enable", False)
        self.start_ready_until = (ctx.RawValue("d") if physical_start
                              and getattr(args, "direct_competition_control", False) and replay is None else None)
        self.ready_led_since = self.ready_led_deadline = 0.0
        self.shutdown_report = LatestPacket(ctx, 16 * 1024)
        self.replay_authority = getattr(args, "_replay_authority", None)
        self.field_authority = None
        self.authority_process = None
        direct_profile = getattr(args, "direct_competition_control", False) and replay is None
        if replay is not None and getattr(args, "direct_competition_control", False):
            if args.enable_drive_control or not getattr(self.replay_authority, "direct", False):
                raise ValueError("Direct competition replay requires simulated outputs and direct replay authority")
        direct_field = direct_profile or os.getenv("CARLTRON_AUTHORITY_DIRECT") == "1"
        separate_field = direct_profile or os.getenv("CARLTRON_SEPARATE_AUTHORITY") == "1"
        if direct_field and (not self.args.motion_process or not separate_field
                             or replay is not None or self.args.lab_motion_shared_interpreter):
            raise ValueError("Live direct safety requires the isolated foreground field authority")
        if separate_field:
            physical = bool((getattr(args, "official_run", False) or getattr(args, "lab_open_campaign", None))
                            and direct_profile and args.deadman_source == "physical")
            supervised = perception.shared.terminal_control_fd is not None and optical_veto is not None
            if replay is not None or not (physical or supervised) or not hasattr(perception.competition_estimator, "bus"):
                raise ValueError("Separate authority needs an independent estimator and an official start gate or supervised field vetoes")
            from .command_authority import AuthorityChannel
            path = (Path(args.drive_debug_log).parent if args.drive_debug_log else Path(args.log_root)) / "field-authorization.json"
            self.field_authority = AuthorityChannel("process", path, field=True,
                                                   probe=os.getenv("CARLTRON_AUTHORITY_PROBE") == "1",
                                                   notify=os.getenv("CARLTRON_AUTHORITY_NOTIFY") == "1",
                                                   direct=direct_field, poll=direct_profile, physical_start=physical)
        if self.replay_authority is not None and (replay is None or self.args.enable_drive_control):
            raise ValueError("Experimental command authority requires disabled hardware")
        separate = self.field_authority or self.replay_authority
        direct_authority = separate if getattr(separate, "direct", False) else None
        self.stationary_direct_writer = None
        if separate is not None and separate.mode == "process":
            from .command_authority import run_authority
            self.authority_process = ctx.Process(target=run_authority,
                args=(args, separate, self.mailbox, self.shutdown, self.control_cpu),
                name="separate-command-authority")
        self.report = Path(args.drive_debug_log).parent / "motion-owner.json" if args.drive_debug_log else Path(args.log_root) / "motion-owner.json"
        self.report.parent.mkdir(parents=True, exist_ok=True)
        self.inline = args.lab_motion_shared_interpreter
        self.optical_process = None
        self.optical_mailbox = None
        if optical_veto is not None and not self.inline:
            # Process.start() releases its argument references before the child
            # necessarily opens the named semaphore on Linux.
            self.optical_mailbox = LatestPacket(ctx, 256)
            self.optical_process = ctx.Process(target=run_optical_source,
                args=(args, self.optical_mailbox, self.shutdown), name="competition-optical-veto")
        terminal = None
        if replay is None and not self.inline and perception.shared.terminal_control_fd is not None:
            from multiprocessing.reduction import DupFd
            terminal = DupFd(perception.shared.terminal_control_fd)
        factory = threading.Thread if self.inline else ctx.Process
        self.process = factory(target=run_motion, args=(args, self.mailbox, self.applied, self.raw, self.traces,
                                     self.shutdown, self.heartbeat, self.shutdown_report, replay,
                                     getattr(perception.competition_estimator, "bus", None), self.optical_mailbox,
                                     terminal, self.control_cpu, self.replay_authority, direct_authority,
                                     self.start_ready_until),
                               name="competition-motion")
        if self.inline:
            self.process.daemon = True
        self.finish = threading.Event()
        self.snapshot_stop = threading.Event()
        self.raw_finished = threading.Event()
        self.last_raw_otos_t = 0.0
        self.last_good_otos_t = 0.0
        self.pose_condition = threading.Condition()
        self.observed_poses = deque(maxlen=512)
        self.observation_drops = 0
        self.estimator_ingress_age_ms = deque(maxlen=100000)
        self.threads = []
        self.stop_seq = 0
        self.last_stop = None
        self.previous_enabled = True
        self.synthetic_reference = None
        self.last_applied = ("", 0., None, 0.)
        self.applied_seq = 0
        self.led = ({}, {})
        self.led_t = -math.inf
        self.bench_start = None
        self.bench_trace_pauses = set()
        self.publications = deque(maxlen=30000)
        self.authority_stages = deque(maxlen=30000)
        self.mailbox_stages = deque(maxlen=30000)
        self.safety_snapshot_stages = deque(maxlen=30000)
        self.parent_gc_pauses = deque(maxlen=256)
        self.parent_gc_start = 0.
        self.parent_gc_callback = self._observe_parent_gc
        self.defer_parent_gc = not self.inline
        self.restore_parent_gc = False

    def start_inputs_ready(self, now, scan_t, *, pipeline_ready=True):
        otos_t = self.last_raw_otos_t
        ready = pipeline_ready and 0.0 <= now - otos_t <= .060 and 0.0 <= now - scan_t <= .170
        if self.start_ready_until is None:
            return ready

        heartbeat_t = self.heartbeat.value
        ready = ready and 0.0 <= now - heartbeat_t <= .060
        good_otos_t = self.last_good_otos_t
        # Qualify the visual cue before admitting an official physical start.
        if ready and 0.0 <= now - good_otos_t <= .060:
            if now >= self.ready_led_deadline:
                self.ready_led_since = now
            self.ready_led_deadline = min(good_otos_t + .060, scan_t + .170, heartbeat_t + .060)
            self.start_ready_until.value = (
                self.ready_led_deadline if now - self.ready_led_since >= self.READY_LED_STABLE_S else 0.0
            )
        else:
            self.ready_led_deadline = self.start_ready_until.value = 0.0
        return now < self.start_ready_until.value if getattr(self.args, "official_run", False) else ready

    def start(self):
        self.logger._open_drive_debug_log()
        source = self.field_authority or self.replay_authority
        direct = getattr(source, "direct", False)
        if direct:
            stationary = (self.replay is None and not self.args.enable_drive_control
                          and not getattr(self.args, "competition_live_obstacles", False)
                          and not getattr(self.args, "lab_open_campaign", None))
            writer = source.attach_direct(self.perception, use_planner=not stationary and source.mission_otos is None)
            if stationary:
                self.stationary_direct_writer = writer
        elif source is not None and source.field:
            self.perception.shared._observe_authority_plan = source.observe_plan
        self.process.start()
        if self.authority_process is not None:
            self.authority_process.start()
        self.started = time.monotonic()
        gc.callbacks.append(self.parent_gc_callback)
        if self.optical_process is not None:
            self.optical_process.start()
        if self.args.enable_drive_control or self.replay is not None or getattr(self.args, "lab_open_campaign", None):
            self.perception.shared.drivebase_applied_motion = self.read_applied_motion
            self.perception.shared.drivebase_brake_since = self.read_brake_since
        workers = (self._raw_loop, self._pose_observer_loop, self._trace_loop)
        if not direct or self.stationary_direct_writer is not None:
            workers += (self._publish_loop,)
        for fn in workers:
            thread = threading.Thread(target=fn, name=fn.__name__, daemon=True)
            self.threads.append(thread)
            thread.start()
        # Cyclic collection can pause every parent thread, including authority
        # publication. The child actuator and recorder retain their own GC.
        self.restore_parent_gc = self.defer_parent_gc and gc.isenabled()
        if self.restore_parent_gc:
            gc.disable()

    def _read_applied_receipt(self):
        self.applied_seq, receipt = self.applied.take(self.applied_seq)
        if receipt is not None:
            self.last_applied = receipt
        return self.last_applied

    def read_applied_motion(self):
        return self._read_applied_receipt()[:2]

    def read_brake_since(self, now):
        mode, _, brake_since, observed = self._read_applied_receipt()
        if mode == "brake" and 0 <= now-observed <= .040:
            return brake_since
        return None

    def _observe_parent_gc(self, phase, info):
        now = time.monotonic()
        if phase == "start":
            self.parent_gc_start = now
        elif self.parent_gc_start and now-self.parent_gc_start > .002:
            self.parent_gc_pauses.append((self.parent_gc_start, now, info["generation"]))

    def _stationary_plan(self, now):
        p = self.perception
        # Only the process with memory outputs sees these rehearsal paths.
        if self.synthetic_reference is None:
            from .navigation_steering import SteeringPath, SteeringReference
            pose = p.competition_estimator.sample(now)
            h = math.radians(pose.h)
            self.synthetic_reference = []
            for n in range(64):
                bend = .5*math.sin(2*math.pi*n/64)
                points = [dict(x=pose.x+math.cos(h)*d-math.sin(h)*bend*d*d,
                               y=pose.y+math.sin(h)*d+math.cos(h)*bend*d*d, distance_m=d)
                          for d in (i*.025 for i in range(56))]
                path = SteeringPath.from_navigation(dict(path=points, straightness_metrics={}, lookahead_distance_m=.34))
                self.synthetic_reference.append(SteeringReference(path, 0., .05))
            self.bench_start = time.monotonic()
            p.competition_estimator.inhibited_bench_start = self.bench_start
        elapsed = max(0., now-self.bench_start)
        if 6.0 <= elapsed < 6.15:
            return None
        command = dict(source="navigation", reason="ok", enabled=True, preview_only=True,
                       actuation_allowed=True, t=now, published_t=now,
                       target_speed_mps=.7, raw_target_speed_mps=.7, steering_norm=0., steering_deg=0.)
        return command, (now, self.synthetic_reference[int(elapsed*64) % 64])

    def _publish(self, timing=None):
        p = self.perception
        separate = self.field_authority or self.replay_authority
        worker = p.competition_estimator.worker
        stationary = (not self.args.enable_drive_control and self.replay is None and worker is not None
                      and not getattr(self.args, "competition_live_obstacles", False))
        if separate is not None:
            from .command_authority import publish_inputs
            override = self._stationary_plan(time.monotonic()) if stationary else None
            if self.stationary_direct_writer is not None:
                if override is None:
                    separate.snapshot_pause.set()
                else:
                    self.stationary_direct_writer(*override)
                    separate.snapshot_pause.clear()
                return
            pause = getattr(separate, "snapshot_pause", None)
            if (not stationary or override is not None) and (pause is None or not pause.is_set()):
                publish_inputs(separate, p, self.led, override, timing=timing)
            return
        began = time.monotonic()
        cpu = time.thread_time()
        timing = []
        command, reference = p.shared.motion_authority_for_actuation(self.args, timing)
        checked = time.monotonic()
        now = timing[0]
        snapshot, error = None, None
        if worker is not None and not hasattr(p.competition_estimator, "bus"):
            with worker.lock:
                snapshot, error = worker.snapshot, worker.error
        if stationary:
            override = self._stationary_plan(now)
            if override is None:
                return
            command, reference = override
        enabled = bool(command.get("actuation_allowed"))
        if not enabled and self.previous_enabled:
            self.stop_seq += 1
            self.last_stop = command
        self.previous_enabled = enabled
        # Bound both the original plan and the authority/safety heartbeat.
        valid_until = now+.06
        plan_deadline = valid_until
        if enabled:
            plan_deadline = command["t"]+self.args.drive_control_command_timeout_s
            deadman = command.get("deadman") or {}
            if "age_ms" in deadman:  # remaining time returned by _simple_drive_deadman
                valid_until = min(valid_until, deadman["t"]+deadman["age_ms"]*.001)
        before_write = time.monotonic()
        mailbox_timing = []
        published = self.mailbox.put(dict(issued=now, valid_until=valid_until, plan_deadline=plan_deadline,
            command=command, reference=reference, estimator=(snapshot, error),
            clearance=p._otos_travel_near_field, led=self.led, stop_seq=self.stop_seq, last_stop=self.last_stop),
            timing=mailbox_timing)
        finished = time.monotonic()
        self.mailbox_stages.append((*mailbox_timing, finished, self.mailbox.seq.value, published))
        self.publications.append((now, finished, published))
        self.authority_stages.append((began, now, checked, before_write, finished, time.thread_time()-cpu,
                                      self.mailbox.seq.value, "published" if published else "mailbox_timeout"))

    def _update_led(self):
        p = self.perception
        now = time.monotonic()
        if now - self.led_t >= .15:
            payload = p.shared.cached_payload() or {}
            nav = payload.get("navigation") or {}
            led = dict(competition_start=payload.get("competition_start"),
                       navigation={k: nav.get(k) for k in ("color_confirmation","hold_reason")})
            self.led = led, {"lidar_scan_arrival": p.shared.timing_snapshot().get("lidar_scan_arrival", {})}
            self.led_t = now

    def _publish_loop(self):
        if self.control_cpu is not None:
            os.sched_setaffinity(0, {self.control_cpu})
        period = 1/self.args.drive_control_rate
        deadline = time.monotonic()
        requested_wake = deadline
        source = self.field_authority or self.replay_authority
        probe = source is not None and source.probe
        # This wait only stops a parent thread. The notified path does not
        # share its timer's condition lock with the motion and authority processes.
        stop = self.snapshot_stop if source is not None and source.local_capture_timer else self.shutdown
        while not stop.is_set():
            timing = [requested_wake, time.monotonic()] if probe else None
            cpu = time.thread_time() if probe else None
            try:
                self._publish(timing)
            except ValueError as exc:
                if self.args.enable_drive_control:
                    print(f"Motion publication rejected: {exc}", file=sys.stderr, flush=True)
            deadline += period
            requested_wake = deadline
            if timing is not None and len(timing) == 13:
                self.safety_snapshot_stages.append((*timing, time.thread_time()-cpu, time.monotonic()))
            stop.wait(max(0., deadline-time.monotonic()))
            deadline = max(deadline, time.monotonic()-period)

    def _raw_loop(self):
        from .perception import Pose
        pending = 0
        while True:
            try:
                record = self.raw.get(timeout=.08)
            except queue.Empty:
                if self.finish.is_set():
                    self.raw_finished.set()
                    with self.pose_condition:
                        self.pose_condition.notify_all()
                    return
                continue
            if self.replay is not None:
                self.replay.wait_for_parent(record["received_t"])
            if self.raw_capture is not None:
                self.raw_capture.submit(record)
            self.last_raw_otos_t = record["received_t"]
            pending |= record.get("dropped_status_bits", 0)
            status = record["status"]
            if not record["admitted_to_control"]:
                pending |= status & 0xc2
                continue
            pose = Pose(record["received_t"], *record["position_m_deg"], *record["velocity_mps_dps"],
                        otos_status_raw=status|pending, otos_status_read_s=record["status_t"],
                        read_started_s=record["started_t"], read_completed_s=record["received_t"])
            pending = 0
            if not pose.otos_status_raw & 0xC2:
                self.last_good_otos_t = pose.t
            if self.args.navigation_otos_travel_fallback:
                self.perception._near_field_otos.append(pose)
            self.perception.competition_estimator.add_otos(pose, observe=False)
            self.estimator_ingress_age_ms.append(1000*(time.monotonic()-pose.t))
            with self.pose_condition:
                if len(self.observed_poses) == self.observed_poses.maxlen:
                    self.observation_drops += 1
                self.observed_poses.append(pose)
                self.pose_condition.notify()

    def _pose_observer_loop(self):
        # A busy shared perception/UI lock or a passive comparison must never
        # leave fresh samples waiting behind it on the way into the estimator.
        while True:
            with self.pose_condition:
                self.pose_condition.wait_for(lambda: self.observed_poses or self.raw_finished.is_set(), timeout=.1)
                if not self.observed_poses:
                    if self.raw_finished.is_set() or self.finish.is_set() and not self.threads[0].is_alive():
                        return
                    continue
                samples = list(self.observed_poses)
                self.observed_poses.clear()
            self.perception.shared.update_otos_batch(samples)
            observer = self.perception.competition_estimator.control_odometry
            if observer is not None:
                for pose in samples:
                    observer.observe(pose)

    def _trace_loop(self):
        last = None
        while True:
            if not self.args.enable_drive_control and self.bench_start is not None:
                elapsed = time.monotonic()-self.bench_start
                for start, hold in ((2., .05), (3., .10), (4., .25)):
                    if elapsed >= start and start not in self.bench_trace_pauses:
                        self.bench_trace_pauses.add(start)
                        time.sleep(hold)
            self._update_led()
            try:
                item = self.traces.get(timeout=.08)
            except queue.Empty:
                if self.finish.is_set():
                    return
                continue
            _, cmd, _, sample, after, *_ = item
            metrics = sample[0]
            t = metrics.get("drive_telemetry_t")
            if (self.args.enable_drive_control or self.replay is not None) and t is not None and t != last:
                self.perception.update_drive_actuation_status(cmd, now=after)
                self.perception.update_drivebase_telemetry(metrics, now=t)
                last = t
            if self.logger.drive_log_queue is not None:
                try:
                    self.logger.drive_log_queue.put_nowait(item)
                except queue.Full:
                    self.logger.drive_log_dropped_rows += 1

    def failed(self):
        beat = self.heartbeat.value
        expired = time.monotonic()-(beat or self.started) > (.25 if beat else 12.)
        return (not self.process.is_alive() or expired or any(not t.is_alive() for t in self.threads)
                or self.authority_process is not None and not self.authority_process.is_alive()
                or self.optical_process is not None and not self.optical_process.is_alive())

    def _join_motion_owner(self, unhealthy):
        # The healthy owner neutralizes immediately, then finishes PWM cleanup
        # and drains its multiprocessing queues while the parent still reads.
        # The short emergency deadline and the live command watchdog are unchanged.
        joined_at = time.monotonic()
        self.process.join(timeout=.10 if unhealthy else 3.)
        timed_out = self.process.is_alive()
        if timed_out and not self.inline:
            self.process.kill()
            self.process.join()
        exitcode = getattr(self.process, "exitcode", None)
        if self.args.enable_drive_control and (exitcode or timed_out):
            # Only after the sole writer has exited. Its last hardware PWM setting
            # can persist after SIGKILL.
            from . import hw_pwm
            hw_pwm.coast()
        return exitcode, timed_out, (time.monotonic()-joined_at)*1000.

    def stop(self):
        unhealthy = self.failed()
        gc.callbacks.remove(self.parent_gc_callback)
        self.snapshot_stop.set()
        self.shutdown.set()
        if self.authority_process is not None:
            self.authority_process.join(timeout=.50)
            if self.authority_process.is_alive():
                self.authority_process.terminate()
                self.authority_process.join(timeout=.50)
        if self.optical_process is not None and self.optical_process.pid is not None:
            self.optical_process.join(timeout=.35)
            if self.optical_process.is_alive():
                self.optical_process.terminate()
                self.optical_process.join(timeout=.35)
        exitcode, timed_out, join_ms = self._join_motion_owner(unhealthy)
        self.finish.set()
        for thread in self.threads:
            thread.join(timeout=2)
        if self.restore_parent_gc:
            gc.enable()
        self.perception.shared.drivebase_applied_motion = None
        self.perception.shared.drivebase_brake_since = None
        source = self.field_authority or self.replay_authority
        if source is not None and source.field:
            self.perception.shared._observe_authority_plan = None
            if source.direct:
                self.perception._publish_authority_clearance = None
        if source is not None:
            source.close()
        self.logger._close_drive_debug_log()
        self.raw.close()
        self.traces.close()
        _, shutdown_result = self.shutdown_report.take(0)
        no_report = "Motion owner did not return its shutdown report"
        result = shutdown_result if shutdown_result is not None else {"shutdown_error": no_report}
        result.update(shutdown_join_ms=join_ms, shutdown_join_timed_out=timed_out, shutdown_exitcode=exitcode)
        if exitcode or timed_out and (self.inline or shutdown_result is None):
            result["shutdown_error"] = f"motion owner failed to shut down cleanly (exit {exitcode})"
        from statistics import quantiles
        sent = [end for _, end, ok in self.publications if ok]
        gaps = sorted((b-a)*1000 for a,b in zip(sent, sent[1:]))
        result["mission_transfer"] = dict(attempts=len(self.publications), missed_writes=len(self.publications)-len(sent),
            max_gap_ms=max(gaps, default=None), p99_gap_ms=quantiles(gaps, n=100)[98] if len(gaps)>1 else None,
            gaps_over_40_ms=[(t, (t-s)*1000) for s,t in zip(sent,sent[1:]) if t-s>.04])
        self.report.with_name("authority-stages.json").write_text(json.dumps(dict(
            columns=("began_s","lock_entered_s","checked_s","before_write_s","write_done_s",
                     "thread_cpu_s","generation","result"), rows=list(self.authority_stages))),
            encoding="utf-8")
        self.report.with_name("mailbox-stages.json").write_text(json.dumps(dict(
            columns=("serialize_start_s", "serialize_end_s", "lock_attempt_s", "lock_return_s",
                     "commit_end_s", "generation", "published"), rows=list(self.mailbox_stages))),
            encoding="utf-8")
        if source is not None and source.probe:
            self.report.with_name("safety-snapshot-stages.json").write_text(json.dumps(dict(
                columns=("scheduled_s", "woke_s", "lock_attempt_s", "sampled_s", "lock_released_s",
                         "serialize_start_s", "serialize_end_s", "mailbox_lock_attempt_s",
                         "mailbox_lock_return_s", "commit_end_s", "generation", "published", "notified_s", "thread_cpu_s",
                         "wait_entered_s"),
                rows=list(self.safety_snapshot_stages))), encoding="utf-8")
        result["parent_memory_collection"] = dict(frozen_objects=gc.get_freeze_count(),
                                                   paused_during_motion=self.defer_parent_gc,
                                                   pauses_over_2_ms=list(self.parent_gc_pauses))
        if sys.platform.startswith("linux"):
            import resource
            result["parent_peak_rss_kib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        result.update(observer_history_drops=self.observation_drops, recorder_drops=self.logger.drive_log_dropped_rows)
        result["control_cpu"] = self.control_cpu
        result["separate_field_authority"] = self.field_authority is not None
        if self.estimator_ingress_age_ms:
            import numpy as np
            key = ("otos_read_to_parent_history_ms" if hasattr(self.perception.competition_estimator, "bus")
                   else "otos_read_to_estimator_submit_ms")
            result[key] = dict(zip(("median", "p95", "p99", "max"),
                np.percentile(self.estimator_ingress_age_ms, (50, 95, 99, 100)).tolist()))
        if self.bench_start is not None:
            result.update(rehearsal_start=self.bench_start, trace_pause_starts=sorted(self.bench_trace_pauses))
        self.report.write_text(json.dumps(result), encoding="utf-8")
        if result.get("shutdown_error"):
            raise RuntimeError(result["shutdown_error"])
