"""Record the survey's onboard localization independently of steering commands."""

import json
import math
import sys
import threading
import time
from types import SimpleNamespace


TRACE_NAME = "localization-pose.jsonl"
RATE_HZ = 100


class LocalizationPoseTrace:
    def __init__(self, path, *, flush_period=.25):
        self.path = path
        self.flush_period = flush_period
        self.stop = threading.Event()
        self.thread = None
        self.error = None

    def start(self, reader, qualify):
        # Fail before motion starts if the requested survey file cannot open.
        stream = self.path.open("x", encoding="utf-8")
        self.thread = threading.Thread(target=self._run, args=(stream, reader, qualify),
                                       name="SurveyLocalizationTrace", daemon=True)
        try:
            self.thread.start()
        except BaseException:
            stream.close()
            self.thread = None
            raise

    def _run(self, stream, reader, qualify):
        field = SimpleNamespace(snapshot=None, error=None)
        next_tick = time.monotonic()
        next_flush = next_tick
        try:
            with stream:
                while not self.stop.is_set():
                    reader.refresh(field)
                    observed = time.monotonic()
                    row = dict(available_s=observed, qualified=False)
                    try:
                        pose = qualify(field.snapshot, field.error, observed, False, False)
                        values = (pose.t, pose.source_t, pose.published_s, pose.x, pose.y, pose.h,
                                  pose.map_age_s, pose.xy_sigma_m)
                        if not all(map(math.isfinite, values)) or max(values[:3]) > observed:
                            raise ValueError("localization timestamps or geometry are invalid")
                    except ValueError as exc:
                        row["reason"] = field.error or str(exc)
                    else:
                        row.update(qualified=True, pose_s=pose.t, source_s=pose.source_t,
                                   published_s=pose.published_s, x_m=pose.x, y_m=pose.y,
                                   yaw_rad=pose.h, map_age_s=pose.map_age_s, xy_sigma_m=pose.xy_sigma_m)
                    stream.write(json.dumps(row, separators=(",", ":"), allow_nan=False)+"\n")
                    if observed >= next_flush:
                        stream.flush()
                        next_flush = observed+self.flush_period
                    next_tick = max(next_tick+1/RATE_HZ, observed+1/RATE_HZ)
                    self.stop.wait(max(0., next_tick-time.monotonic()))
        except Exception as exc:
            self.error = exc

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, trace):
        if self.thread is None:
            return
        self.stop.set()
        self.thread.join(2.)
        failure = "Localization trace did not close" if self.thread.is_alive() else (
            f"Localization trace stopped: {self.error}" if self.error is not None else None)
        if failure is not None:
            if exc_type is None:
                raise RuntimeError(failure)
            print(failure, file=sys.stderr, flush=True)


def trace_has_pose(path):
    """Require at least two distinct qualified epochs before calling capture ready."""
    with path.open(encoding="utf-8") as stream:
        valid = {row["pose_s"] for line in stream if (row := json.loads(line)).get("qualified")}
    return len(valid) >= 2
