"""Call the frozen, hardware-independent production lane controller."""

from hashlib import sha256
import json
from pathlib import Path
from types import ModuleType


def load_source(folder):
    folder = Path(folder)
    source = folder / "parking_control.py"
    manifest = json.loads((folder / "source.json").read_bytes())
    payload = source.read_bytes()
    if sha256(payload).hexdigest() != manifest["sha256"]:
        raise ValueError("Parking controller source hash mismatch")
    module = ModuleType("carltron_award_parking_control")
    exec(compile(payload, str(source), "exec"), vars(module))
    return module


class RuntimeLane:
    def __init__(self, folder, initial_speed, policy):
        if policy not in ("baseline", "target-model"):
            raise ValueError("Unknown lane policy")
        self.lane = load_source(folder).LaneApproachControl(float(initial_speed), 0.0)
        self.policy = policy

    def step(self, cap, speed, dt, progress):
        target, effort = self.lane.update(float(cap), float(speed), float(dt), float(progress), self.policy)
        return [float(target), float(effort), float(self.lane.policy == "target-model")]
