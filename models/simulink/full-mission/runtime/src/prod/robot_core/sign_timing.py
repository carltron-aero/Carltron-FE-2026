"""Optional JSONL evidence for obstacle confirmation on the robot clock."""

import json
import math
import queue
import sys
import threading
import time
from pathlib import Path


def clock_bracket():
    before = time.monotonic_ns()
    boot = time.clock_gettime_ns(time.CLOCK_BOOTTIME) if hasattr(time, "CLOCK_BOOTTIME") else None
    return {"monotonicBeforeNs": before, "boottimeNs": boot, "monotonicAfterNs": time.monotonic_ns()}


def scan_evidence(scan):
    return {
        "midpointS": float(scan.t), "startS": float(scan.start_t), "endS": float(scan.end_t),
        "timestampSource": str(scan.timestamp_source),
    }


def record_camera(log, slot, event):
    def optional_number(key, convert):
        try:
            value = convert(event.get(key))
            return value if math.isfinite(value) else None
        except (TypeError, ValueError, OverflowError):
            return None

    log.record(
        "camera_result", slot=slot, measurementId=str(event.get("measurement_id") or ""),
        requestS=optional_number("request_t", float), resultReadyS=optional_number("result_t", float),
        drainedS=time.monotonic(), requestScan=event.get("timing_source_scan"),
        exposureBoottimeNs=optional_number("used_ts_ns", int),
        queryBoottimeNs=optional_number("query_ts_ns", int), label=str(event.get("label") or ""),
        isMeasurement=bool(event.get("real_measurement")),
    )


class SignTimingLog:
    def __init__(self, path, *, capacity=1024):
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        self.file = target.open("x", encoding="utf-8", newline="\n")
        self.queue = queue.Queue(maxsize=capacity)
        self.lock = threading.Lock()
        self.stopping = threading.Event()
        self.count = 0
        self.dropped = 0
        self.header = {"kind": "start", "format": "carltron-sign-timing-v1", "clock": clock_bracket()}
        self.thread = threading.Thread(target=self._write, name="sign-timing-log", daemon=True)
        self.thread.start()

    def record(self, kind, **fields):
        with self.lock:
            if self.stopping.is_set():
                return
            self.count += 1
            try:
                self.queue.put_nowait({"kind": kind, "sequence": self.count, **fields})
            except queue.Full:
                self.dropped += 1

    def _write(self):
        def emit(item):
            self.file.write(json.dumps(item, allow_nan=False, separators=(",", ":")) + "\n")

        try:
            with self.file:
                emit(self.header)
                while not self.stopping.is_set() or not self.queue.empty():
                    try:
                        item = self.queue.get(timeout=.05)
                    except queue.Empty:
                        continue
                    emit(item)
                emit({"kind": "end", "eventsOffered": self.count, "eventsDropped": self.dropped,
                      "clock": clock_bracket()})
        except (OSError, TypeError, ValueError) as exc:
            with self.lock:
                self.stopping.set()
            print(f"Sign timing log stopped: {exc}", file=sys.stderr)

    def close(self):
        with self.lock:
            self.stopping.set()
        self.thread.join(timeout=1.)
        if self.thread.is_alive():
            print("Sign timing log has not finished draining.", file=sys.stderr)
