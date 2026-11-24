"""Place the field supervisor in normal work. Only localization moves to estimate."""
import os
from pathlib import Path
import sys

condition, mode, unit, *extra = sys.argv[1:]
if (condition not in {"current", "weighted"} or mode not in {"stationary", "run", "clean"}
        or (mode == "clean" and len(extra) != 3) or (mode != "clean" and extra)):
    raise ValueError("Unknown field condition or mode")
entry, = (line[3:] for line in Path("/proc/self/cgroup").read_text().splitlines() if line.startswith("0::"))
scope = Path("/sys/fs/cgroup") / entry.lstrip("/")
if scope.name != unit + ".scope" or not unit.startswith("carltron-field-"):
    raise RuntimeError(f"Wrong delegated field scope {scope}")
work, estimate = scope / "work", scope / "estimate"
work.mkdir()
estimate.mkdir()
(work / "cgroup.procs").write_text(str(os.getpid()))
(scope / "cgroup.subtree_control").write_text("+cpu")
weight = 300 if condition == "weighted" else 100
(work / "cpu.weight").write_text("100")
(estimate / "cpu.weight").write_text(str(weight))
target = estimate if condition == "weighted" else work
os.environ.update(CARLTRON_LOCALIZATION_CGROUP=str(target), CARLTRON_LOCALIZATION_WEIGHT=str(weight),
                  CARLTRON_FIELD_DESKEW_CODEC="uncompressed")
if mode == "clean":
    os.execvp("taskset", ["taskset", "-c", "0-2", sys.executable, "-B", "run_clean_pair.py", "--owner", *extra])
os.execvp("bash", ["bash", "./run_lidar_field.sh", mode])
