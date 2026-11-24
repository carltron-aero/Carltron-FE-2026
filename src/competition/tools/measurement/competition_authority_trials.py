"""Separate command authorization and fault injections for the replay trials."""
from collections import deque
import json
import multiprocessing as mp
import os
from pathlib import Path
import select
import socket
import threading
import time
from types import SimpleNamespace

from robot_core.motion_process import LatestPacket
from robot_core.perception import SharedTelemetry


class AuthorityChannel:
    def __init__(self, mode, output, *, field=False, probe=False, notify=False, direct=False):
        ctx = mp.get_context("spawn")
        self.mode, self.output = mode, output
        self.field, self.probe = field, probe
        self.inputs = LatestPacket(ctx, 512 * 1024, staged=True)
        self.poll_inputs = field and os.getenv("CARLTRON_AUTHORITY_POLL") == "1"
        if direct and (not field or mode != "process" or not self.poll_inputs):
            raise ValueError("Direct safety inputs require a separate polled authority")
        self.direct = direct
        self.motion_input = LatestPacket(ctx, 256, staged=True) if direct else None
        self.plan_input = LatestPacket(ctx, 512 * 1024) if direct else None
        self.clearance_input = LatestPacket(ctx, 8192, staged=True) if direct else None
        self.pending_stop = ctx.RawValue("Q") if direct else None
        self.snapshot_pause = ctx.Event() if direct else None
        self.local_capture_timer = notify or self.poll_inputs
        self.input_ready = self.input_signal = None
        if notify and not self.poll_inputs:
            self.input_ready, self.input_signal = socket.socketpair()
            self.input_ready.setblocking(False)
            self.input_signal.setblocking(False)
        self.recovery = LatestPacket(ctx, 8192)
        self.recovery_generation = 0
        self.stop_seq = 0
        self.last_stop = None
        self.previous_plan = None
        self.previous_enabled = True
        self.plan_frame = None

    def close(self):
        if self.input_ready is not None:
            self.input_ready.close()
            self.input_signal.close()

    def observe_plan(self, plan, reference):
        if plan is self.previous_plan:
            return
        reverse = plan.get("allow_reverse") and plan.get("reason") in (
            "unpark_reverse_recovery", "close_color_recovery", "planner_blocked_recovery",
            "collision_recovery_reverse")
        enabled = bool(plan.get("enabled") and plan.get("preview_only")
                       and (plan.get("reason") == "ok" or reverse) and not plan.get("terminal_idle"))
        if not enabled and self.previous_enabled:
            self.stop_seq += 1
            self.last_stop = plan
        self.previous_enabled = enabled
        self.previous_plan = plan
        self.plan_frame = plan, reference, self.stop_seq, self.last_stop

    def attach_direct(self, perception, *, use_planner=True):
        shared = perception.shared

        def publish_plan(plan, reference):
            self.observe_plan(plan, reference)
            self.pending_stop.value = self.stop_seq
            self.recovery_generation, updates = self.recovery.take(self.recovery_generation)
            if updates is not None:
                shared._authority_recovery_updates.update(updates)
            plan, ref, stop_seq, last_stop = self.plan_frame
            self.plan_input.put((plan, ref, stop_seq, last_stop, shared.collision_supervisor,
                                 shared.collision_recovery))

        def publish_clearance(clearance):
            self.clearance_input.put((clearance,))

        if use_planner:
            shared._observe_authority_plan = publish_plan
        perception._publish_authority_clearance = publish_clearance
        return publish_plan

    def publish_otos(self, pose):
        if not self.snapshot_pause.is_set():
            self.motion_input.put((pose.t, pose.vh))


class Trial(AuthorityChannel):
    def __init__(self, mode, output, *, field=False, probe=False, notify=False, direct=False):
        super().__init__(mode, output, field=field, probe=probe, notify=notify, direct=direct)
        ctx = mp.get_context("spawn")
        self.stop = ctx.Event()
        self.silence = ctx.Event()
        self.planner_stall = ctx.Event()
        self.parent_stop = ctx.Event()
        if self.snapshot_pause is None:
            self.snapshot_pause = ctx.Event()

    def attach(self, perception):
        preview = perception.update_control_preview

        def controlled_preview():
            if not self.planner_stall.is_set():
                preview()
        perception.update_control_preview = controlled_preview

    def inject(self, start, plan_timeout, *, exercise_source=False):
        stamps = {}
        cases = [
            ("planner_stall", self.planner_stall, 12.5, plan_timeout + .32),
            ("independent_stop", self.stop, 22., .12),
            ("authorization_silence", self.silence, 30., .17),
        ]
        if exercise_source:
            cases.insert(2, ("safety_source_loss", self.snapshot_pause, 26., .18))

        def run():
            for name, gate, elapsed, duration in cases:
                if self.parent_stop.wait(max(0., start+elapsed-time.monotonic())):
                    return
                stamp = time.monotonic()
                gate.set()
                self.parent_stop.wait(duration)
                gate.clear()
                stamps[name] = [stamp, time.monotonic()]

        thread = threading.Thread(target=run, name="authority-fault-injection", daemon=True)
        thread.start()

        def close():
            self.parent_stop.set()
            thread.join(1.)
            self.output.write_text(json.dumps(dict(known_plan_timeout_s=plan_timeout, events=stamps),indent=2),
                                   encoding="utf-8")
        return close

    def inject_snapshot_pause(self, deadline):
        def run():
            if self.parent_stop.wait(max(0., deadline-time.monotonic())):
                return
            lower = time.monotonic()
            self.snapshot_pause.set()
            self.parent_stop.wait(.130)
            self.snapshot_pause.clear()
            self.output.write_text(json.dumps({"snapshot_capture_pause":[lower,time.monotonic()]}),encoding="utf-8")

        thread = threading.Thread(target=run, name="snapshot-fault-injection", daemon=True)
        thread.start()

        def close():
            self.parent_stop.set()
            thread.join(1.)
        return close


def publish_inputs(trial, perception, led, override=None, timing=None):
    shared = perception.shared
    if timing is not None:
        timing.append(time.monotonic())
    with shared._authority_state_lock:
        now = time.monotonic()
        if not trial.field or trial.plan_frame is None:
            trial.observe_plan(*shared._authority_plan)
        plan, ref, stop_seq, last_stop = trial.plan_frame
        if override is not None:
            plan, ref = override
        trial.recovery_generation, updates = trial.recovery.take(trial.recovery_generation)
        if updates is not None:
            shared._authority_recovery_updates.update(updates)
        values = dict(plan=plan, reference=ref, stop_seq=stop_seq, last_stop=last_stop, sampled=now,
            deadman=shared._simple_drive_deadman(now, snapshot=shared._authority_deadman),
            collision_supervisor=shared.collision_supervisor, recovery=shared.collision_recovery,
            otos=(shared.otos.t, shared.otos.vh), clearance=perception._otos_travel_near_field, led=led)
    # Keep the measurement time and the original planner expiry. A fresh
    # transfer of the same plan never renews the planner's own deadline.
    if timing is not None:
        timing.extend((now, time.monotonic()))
    published = trial.inputs.put(values, timing=timing)
    if timing is not None:
        timing.extend((time.monotonic(), trial.inputs.seq.value, published))
    if published and trial.input_signal is not None:
        try:
            trial.input_signal.send(b"\0")
        except BlockingIOError:
            # A full socket already has a wake pending. The shared slot still
            # holds the newest commit and the receiver can skip older ones.
            pass
    if timing is not None:
        timing.append(time.monotonic())


class Evaluator:
    """Own the latches from the existing command evaluator in one loop."""
    _evaluate = SharedTelemetry._evaluate_drive_command
    counter_names = (
        "collision_lidar_active_brake_event_count", "collision_lidar_active_brake_last_event_t",
        "collision_lidar_active_brake_last_trigger_scan_t", "collision_lidar_active_brake_until_t",
        "drive_command_staleness_speed_cap_event_count", "drive_command_staleness_speed_cap_last_age_ms",
        "drive_command_staleness_speed_cap_last_event_t", "drive_command_staleness_speed_cap_until_t",
    )

    def __init__(self, args, trial, view=None):
        self.args, self.trial, self.view = args, trial, view
        self.generation, self.latest = 0, None
        self.stop_seq, self.last_stop = 0, None
        self.source_stop_seq = 0
        self.previous_enabled = False
        self.last_recovery = None
        self._authority_recovery_updates = {}
        self.collision_supervisor = {}
        self.otos = SimpleNamespace(t=0.,vh=0.)
        self.plan_generation = self.clearance_generation = 0
        self.plan_state = self.clearance = self.motion_state = None
        for key in self.counter_names:
            setattr(self, key, 0.)

    def _direct_inputs(self, status):
        self.plan_generation, plan = self.trial.plan_input.take(self.plan_generation)
        self.clearance_generation, clearance = self.trial.clearance_input.take(self.clearance_generation)
        self.generation, motion = self.trial.motion_input.take(self.generation, status=status)
        if plan is not None:
            self.plan_state = plan
        if clearance is not None:
            self.clearance, = clearance
        if motion is not None:
            self.motion_state = motion
        if self.plan_state is None or self.motion_state is None:
            return None
        plan, ref, stop_seq, last_stop, collision, recovery = self.plan_state
        if stop_seq != self.trial.pending_stop.value:
            return None
        # The motion owner independently enforces the required foreground
        # supervisor and optical veto. Replay has its own injected veto.
        return dict(plan=plan, reference=ref, stop_seq=stop_seq, last_stop=last_stop,
                    sampled=self.motion_state[0], otos=self.motion_state,
                    deadman=dict(active=True, fresh=True, source="terminal", reason="terminal_open"),
                    collision_supervisor=collision, recovery=recovery, clearance=self.clearance, led=({}, {}))

    def frame(self):
        if getattr(self.trial, "silence", None) is not None and self.trial.silence.is_set():
            return None
        read_status = [] if self.trial.probe else None
        if getattr(self.trial, "direct", False):
            src = self._direct_inputs(read_status)
        else:
            self.generation, fresh = self.trial.inputs.take(self.generation, status=read_status)
            if fresh is not None:
                self.latest = fresh
            src = self.latest
        began = time.monotonic()
        if read_status is not None:
            self.input_read = (began, self.generation, read_status[0], src["sampled"] if src else None)
        if src is None:
            return None
        safety_deadline = src["sampled"]+.06 if self.trial.field else float("inf")
        if began >= safety_deadline:
            return None
        deadline = src["plan"].get("t", 0.) + self.args.drive_control_command_timeout_s
        deadman = dict(src["deadman"])
        if "age_ms" in deadman:
            deadline_deadman = deadman["t"] + deadman["age_ms"] * .001
            if deadline_deadman < began:
                deadman.update(active=False,fresh=False)
        else:
            # A terminal is independently checked by the motion owner's
            # veto on the field path. This trial injects that stop locally.
            deadline_deadman = float("inf")
        self.collision_supervisor = src["collision_supervisor"]
        if self.view is None:
            self.otos.t, self.otos.vh = src["otos"]
        else:
            self.otos = self.view.otos
        recovery = dict(src["recovery"])
        if recovery.get("state") in ("reversing", "creep"):
            self._authority_recovery_updates.clear()
        else:
            recovery.update(self._authority_recovery_updates)
        cmd = self._evaluate(self.args, began, dict(src["plan"]), deadman, recovery, authority_only=True)
        enabled = cmd["actuation_allowed"]
        if src["stop_seq"] > self.source_stop_seq:
            self.source_stop_seq = src["stop_seq"]
            self.stop_seq += 1
            self.last_stop = self._evaluate(self.args, began, dict(src["last_stop"]), deadman,
                                            dict(recovery), authority_only=True)
        elif not enabled and self.previous_enabled:
            self.stop_seq += 1
            self.last_stop = cmd
        self.previous_enabled = enabled
        if self.trial.field and self._authority_recovery_updates != self.last_recovery:
            if self.trial.recovery.put(self._authority_recovery_updates):
                self.last_recovery = dict(self._authority_recovery_updates)
        return dict(issued=began, valid_until=min(began+.06, safety_deadline,
                                                 deadline_deadman if enabled else float("inf")),
                    safety_sampled=src["sampled"],
                    plan_deadline=deadline, command=cmd, reference=src["reference"], estimator=(None,None),
                    clearance=src["clearance"],led=src["led"],stop_seq=self.stop_seq,last_stop=self.last_stop,
                    source_stop_seq=self.source_stop_seq)


def run_authority(args, trial, outbox, shutdown, cpu):
    if args.enable_drive_control and not trial.field:
        raise ValueError("Experimental command authority requires disabled hardware")
    if cpu is not None:
        os.sched_setaffinity(0, {cpu})
    evaluator = Evaluator(args, trial)
    parent = mp.parent_process()
    period = 1/args.drive_control_rate
    deadline = time.monotonic()
    ready = trial.input_ready
    issued = deque(maxlen=20000)
    transfers = deque(maxlen=20000)
    reads = deque(maxlen=20000)
    direct = getattr(trial, "direct", False)
    try:
        while not shutdown.is_set() and parent.is_alive():
            evaluator.input_read = None
            frame = evaluator.frame()
            if evaluator.input_read is not None:
                reads.append((deadline, *evaluator.input_read, frame is not None))
            if frame is not None:
                published = outbox.put(frame)
                stamp = time.monotonic()
                if published:
                    issued.append(frame["issued"])
                transfers.append((frame["safety_sampled"], frame["issued"], stamp, published))
            if trial.poll_inputs:
                deadline = time.monotonic() + period
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    time.sleep(min(.002, remaining))
                    # This generation is a wake hint. frame() reads the packet
                    # under its lock and checks the original sample and plan.
                    if direct:
                        pending = (trial.motion_input.seq.value != evaluator.generation
                                   or trial.plan_input.seq.value != evaluator.plan_generation
                                   or trial.clearance_input.seq.value != evaluator.clearance_generation)
                    else:
                        pending = trial.inputs.seq.value != evaluator.generation
                    if pending:
                        break
                deadline = min(deadline, time.monotonic())
            elif ready is not None:
                # A commit wakes the evaluator. The periodic wake still checks
                # expiry if commits or notifications stop.
                deadline = time.monotonic()+period
                if select.select([ready], [], [], period)[0]:
                    ready.recv(4096)
                deadline = min(deadline, time.monotonic())
            else:
                deadline = max(deadline+period,time.monotonic()-period)
                shutdown.wait(max(0.,deadline-time.monotonic()))
    finally:
        trial.output.with_name("process-authorization.json").write_text(
            json.dumps({"input_wait":"direct" if direct else ("poll" if trial.poll_inputs else
                        ("socket" if ready is not None else "periodic")),
                        "issued_s":list(issued),
                        "transfers":list(transfers),
                        "columns":["safety_sampled","issued","committed","published"],
                        "input_reads":{"columns":["scheduled_s","read_done_s","generation","status",
                                                  "sampled_s","frame_ready"],"rows":list(reads)}}),encoding="utf-8")
