"""Collect Linux task and system counters outside the competition processes."""
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import signal
import time


ROLES = ("snapshot", "filter", "map-fit", "navigation", "authority")
TASK_COLUMNS = ("before_s", "after_s", "cpu_ns", "runnable_wait_ns", "time_slices",
                "voluntary_switches", "involuntary_switches", "state")
HEALTH = {
    "cpu_pressure": "/proc/pressure/cpu",
    "io_pressure": "/proc/pressure/io",
    "temperature_millic": "/sys/class/thermal/thermal_zone0/temp",
    "cpu_frequency_khz": "/sys/devices/system/cpu/cpufreq/policy0/scaling_cur_freq",
    "sd_device_counters": "/sys/block/mmcblk0/stat",
    "dirty_memory": "/proc/meminfo",
}


def identify(role, pid, tid):
    """Called once by the worker's owner, outside the timed loop."""
    root = os.environ.get("CARLTRON_TIMING_DIR")
    if not root:
        return
    try:
        path = Path(root) / f"{role}.json"
        temporary = path.with_suffix(".partial")
        temporary.write_text(json.dumps(dict(pid=pid, tid=tid)), encoding="utf-8")
        temporary.replace(path)
    except OSError:
        # A diagnostic file failure must not interrupt the active competition.
        pass


def read_task(sched, status):
    before = time.monotonic()
    sched_stats = os.pread(sched.fileno(), 256, 0).split()
    lines = os.pread(status.fileno(), 8192, 0).splitlines()
    contexts = {line.partition(b":")[0]: line.split()[-1] for line in lines if b"ctxt_switches:" in line}
    state = next((line.split()[1].decode() for line in lines if line.startswith(b"State:")), None)
    if len(sched_stats) != 3 or len(contexts) != 2 or state is None:
        raise ProcessLookupError("Task state changed during the read")
    return (before, time.monotonic(), *map(int, sched_stats), int(contexts[b"voluntary_ctxt_switches"]),
            int(contexts[b"nonvoluntary_ctxt_switches"]), state)


def read_health():
    now = time.monotonic()
    values = {}
    for key, path in HEALTH.items():
        try:
            text = Path(path).read_text().strip()
        except OSError:
            continue
        values[key] = [line for line in text.splitlines() if line.startswith(("Dirty:", "Writeback:"))] \
            if key == "dirty_memory" else text
    return dict(monotonic_s=now, **values)


def observe(pid, folder):
    def stop(_signal, _frame):
        nonlocal stopping
        stopping = True

    stopping = False
    signal.signal(signal.SIGTERM, stop)
    proc = Path("/proc") / str(pid)
    started, cpu = time.monotonic(), time.process_time()
    next_health = started
    deadline = started
    handles, identities, series, health, errors = {}, {}, {role: [] for role in ROLES}, [], {}
    worker_turn = 0
    with ExitStack() as opened:
        while not stopping and proc.exists():
            now = time.monotonic()
            if now >= next_health:
                health.append(read_health())
                next_health = now + .5
                for role in (r for r in ROLES if r not in identities):
                    identity_file = folder / f"{role}.json"
                    if not identity_file.exists():
                        continue
                    identity = json.loads(identity_file.read_text())
                    task = Path("/proc") / str(identity["pid"]) / "task" / str(identity["tid"])
                    identities[role] = identity
                    try:
                        with ExitStack() as task_files:
                            sched = task_files.enter_context((task / "schedstat").open("rb"))
                            status = task_files.enter_context((task / "status").open("rb"))
                            opened.enter_context(task_files.pop_all())
                        handles[role] = sched, status
                    except OSError as exc:
                        errors[role] = str(exc)
            for role in ("snapshot", ("filter", "map-fit")[worker_turn], ("navigation", "authority")[worker_turn]):
                if role in handles:
                    try:
                        series[role].append(read_task(*handles[role]))
                    except OSError as exc:
                        del handles[role]
                        errors[role] = str(exc)
            worker_turn = 1 - worker_turn
            deadline = max(deadline + .002, now + .002)
            time.sleep(max(0., deadline - time.monotonic()))
    return dict(owner_pid=pid, observer_pid=os.getpid(), started_s=started, completed_s=time.monotonic(),
                observer_cpu_s=time.process_time() - cpu, columns=TASK_COLUMNS,
                tasks={role: dict(identity=identities.get(role), rows=series[role]) for role in ROLES},
                health=health, task_end_errors=errors)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pid", type=int)
    parser.add_argument("folder", type=Path)
    cli = parser.parse_args()
    result = observe(cli.pid, cli.folder)
    (cli.folder / "external-scheduling.json").write_text(json.dumps(result), encoding="utf-8")
