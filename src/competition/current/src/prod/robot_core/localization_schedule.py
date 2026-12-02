"""Optional CPU placement for the competition localization worker and its fitter."""
import os
from pathlib import Path


def enter_localization_group():
    target = os.environ.get("CARLTRON_LOCALIZATION_CGROUP")
    if target:
        (Path(target) / "cgroup.procs").write_text(str(os.getpid()))
        placement()


def placement():
    target = Path(os.environ["CARLTRON_LOCALIZATION_CGROUP"])
    entry, = (line[3:] for line in Path("/proc/thread-self/cgroup").read_text().splitlines()
              if line.startswith("0::"))
    actual = Path("/sys/fs/cgroup") / entry.lstrip("/")
    status = dict(group=entry, weight=int((actual / "cpu.weight").read_text()),
                  affinity=sorted(os.sched_getaffinity(0)), nice=os.getpriority(os.PRIO_PROCESS, 0),
                  policy=os.sched_getscheduler(0))
    if (actual != target or status["weight"] != int(os.environ["CARLTRON_LOCALIZATION_WEIGHT"])
            or status["affinity"] != [0, 1, 2] or status["nice"] != 0
            or status["policy"] != os.SCHED_OTHER):
        raise RuntimeError(f"Incorrect localization scheduling in {target}: {status}")
    return status
