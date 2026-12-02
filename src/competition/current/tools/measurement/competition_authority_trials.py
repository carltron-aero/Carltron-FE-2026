"""Controlled fault injection for motor-inhibited competition replays."""
import json
import multiprocessing as mp
import os
import signal
import threading
import time

from robot_core.command_authority import AuthorityChannel, Evaluator, publish_inputs, run_authority


class Trial(AuthorityChannel):
    def __init__(self, mode, output, *, field=False, probe=False, notify=False, direct=False, poll=False):
        super().__init__(mode, output, field=field, probe=probe, notify=notify, direct=direct, poll=poll)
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

    def inject(self, start, plan_timeout, *, exercise_source=False, recorder_pid=None):
        stamps = {}
        cases = [
            ("planner_stall", self.planner_stall, 12.5, plan_timeout + .32),
            ("independent_stop", self.stop, 22., .12),
            ("authorization_silence", self.silence, 30., .17),
        ]
        if exercise_source:
            cases.insert(2, ("safety_source_loss", self.snapshot_pause, 26., .18))
        recorder_fd = os.pidfd_open(recorder_pid) if recorder_pid is not None else None
        if recorder_fd is not None:
            cases.insert(0, ("recorder_stall", None, 9., .55))

        def run():
            for name, gate, elapsed, duration in cases:
                if self.parent_stop.wait(max(0., start+elapsed-time.monotonic())):
                    return
                stamp = time.monotonic()
                if gate is None:
                    signal.pidfd_send_signal(recorder_fd, signal.SIGSTOP)
                    try:
                        self.parent_stop.wait(duration)
                    finally:
                        signal.pidfd_send_signal(recorder_fd, signal.SIGCONT)
                else:
                    gate.set()
                    self.parent_stop.wait(duration)
                    gate.clear()
                stamps[name] = [stamp, time.monotonic()]

        thread = threading.Thread(target=run, name="authority-fault-injection", daemon=True)
        thread.start()

        def close():
            self.parent_stop.set()
            thread.join(1.)
            if recorder_fd is not None:
                os.close(recorder_fd)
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
