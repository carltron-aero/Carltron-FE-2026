"""Optional actuation veto using the calibration recorder's read-only pose feed."""

import json
import math
from pathlib import Path
import threading
import time
from urllib.request import Request, urlopen

from .competition_parking import Bay, FIELD_HALF, Position, WALL_STOP, _rect_gap


class OpticalVeto:
    def __init__(self, url, key_file, require_fresh=False):
        self.url = url.rstrip("/") + "/pose"
        self.key = Path(key_file).read_text(encoding="utf-8").strip()
        self.require_fresh = require_fresh
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, name="optical-actuation-veto", daemon=True)
        self.identity = None
        self.frame = None
        self.clearance = math.inf
        self.status = (0.0, False)

    def start(self):
        self.thread.start()

    def stop(self):
        self.stop_event.set()
        self.thread.join(timeout=0.25)

    def reason(self, now):
        valid_through, danger = self.status
        if danger:
            return "external_optical_clearance"
        if self.require_fresh and now > valid_through:
            return "external_optical_pose_stale"
        return ""

    def observe(self, sample, received, rtt):
        age = float(sample["age_ms"]) / 1000 + rtt
        if (sample["valid"] is not True or sample["reference"] != "rear_axle_midpoint"
                or sample.get("reason") or not 0 <= age <= 0.20):
            return
        x, y = map(float, sample["position_mm"])
        yaw = float(sample["heading_deg"])
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return
        identity = (sample["epoch"], sample["calibration_id"], sample["camera"])
        frame = (sample["frame_host_ns"], sample["source_pts_ns"])
        if not all(type(stamp) is int for stamp in frame):
            return
        gap = math.inf
        if identity == self.identity and self.frame is not None:
            elapsed = [(new - old) / 1e9 for new, old in zip(frame, self.frame)]
            if min(elapsed) <= 0.0:
                return
            gap = max(elapsed)
        outline = Bay.outline(Position(x / 1000 - FIELD_HALF, y / 1000 - FIELD_HALF, math.radians(yaw)))
        clearance = min(FIELD_HALF - max(abs(px), abs(py)) for px, py in outline)
        clearance = min(clearance, _rect_gap(outline, -0.5, 0.5, -0.5, 0.5))
        _, danger = self.status
        if gap <= 0.18:
            if clearance <= WALL_STOP and self.clearance <= 0.05:
                danger |= clearance < self.clearance - 0.002 or clearance <= 0 and self.clearance <= 0
            elif clearance > 0.030 and self.clearance > 0.030:
                danger = False
        self.identity, self.frame, self.clearance = identity, frame, clearance
        self.status = (received + 0.20 - age, danger)

    def _run(self):
        while not self.stop_event.is_set():
            begin = time.monotonic()
            try:
                request = Request(self.url, headers={"X-Carltron-Tracking-Key": self.key})
                with urlopen(request, timeout=0.12) as response:
                    raw = response.read(65537)
                received = time.monotonic()
                if len(raw) <= 65536:
                    self.observe(json.loads(raw), received, received - begin)
            except (OSError, KeyError, TypeError, ValueError):
                pass
            self.stop_event.wait(max(0.0, 0.035 - (time.monotonic() - begin)))


def veto_command(command, reason):
    if not reason or command.get("terminal_idle"):
        return command
    return {**command, "actuation_allowed": False, "reason": reason, "target_speed_mps": 0.0,
            "raw_target_speed_mps": 0.0, "direct_drive_power": None, "neutral_stop": False,
            "brake": True, "brake_level": 1.0, "brake_preserve_steering": False,
            "steering_norm": 0.0, "steering_deg": 0.0}
