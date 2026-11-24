"""Release losslessly recorded YUV frames into the competition camera's normal query buffer."""
from collections import deque
import json
from pathlib import Path
import threading
import time

from robot_core import cammanager
from session import read_chunk


class RecordedCamera(cammanager.CamManager):
    def __init__(self, directory, original_shift, *, analog_gain, **kwargs):
        # Only the query and image methods of CamManager are used. No camera device is opened.
        self.directory = directory
        self.original_shift_ns = round(original_shift*1e9)
        quality = json.loads((directory / "capture-quality.json").read_text())
        if not quality["complete_observation_capture"]:
            raise ValueError("Camera recording has missing or invalid frames")
        self.manifest = json.loads((directory / "completion.json").read_text())
        if not self.manifest["complete"]:
            raise ValueError("Camera recording was not finalized")
        self.recording_start = (self.manifest["created_monotonic_ns"] - self.original_shift_ns) * 1e-9
        _, sample = next(self._records("clocks"))
        clocks = json.loads(sample)
        self.old_boot_offset = clocks["boottime_ns"] - (clocks["monotonic_before_ns"]+clocks["monotonic_after_ns"])//2
        self.frame_buffer = deque(maxlen=cammanager.BUFFER_MAX)
        self.ts_hist = deque(maxlen=90)
        self._buf_lock, self._control_lock = threading.Lock(), threading.Lock()
        self._mask_cache = cammanager._MaskCache()
        self.base_analog_gain = self.active_analog_gain = float(analog_gain)
        self.debug_max_previews, self._debug_saved, self.debug_save_dir = 0, 0, None
        self.capture_error = None
        self._stop = threading.Event()
        self.done = threading.Event()
        self.thread = None
        self.released = 0
        self.lateness_ms = []

    def _records(self, name):
        stream = self.manifest["results"][name]
        count = 0
        for filename in stream["chunks"]:
            if Path(filename).name != filename:
                raise ValueError("Unexpected camera chunk path")
            for row, payload in read_chunk(self.directory / filename):
                if row["stream"] != name or row["seq"] != count:
                    raise ValueError("Camera session record sequence mismatch")
                count += 1
                yield row, payload
        if count != stream["written"]:
            raise ValueError("Camera session record count mismatch")

    def start_replay(self, shift, end):
        translation = round(shift*1e9) - self.original_shift_ns
        self.thread = threading.Thread(target=self._release, args=(translation, end), name="recorded-camera", daemon=True)
        self.thread.start()

    def _release(self, translation, end):
        try:
            previous = 0
            boot_offset = cammanager.now_boottime_ns()-time.monotonic_ns()
            for row, payload in self._records("camera"):
                if end is not None and (row["available_ns"]-self.original_shift_ns)*1e-9 > end:
                    return
                deadline = row["available_ns"] + translation
                if deadline < previous:
                    raise ValueError("Camera release time moved backwards")
                previous = deadline
                md = row["metadata"]
                sizes = md["plane_lengths"]
                if len(sizes) != 3 or sum(sizes) != len(payload) or md["pixel_format"] != "YUV420":
                    raise ValueError("Unsupported recorded camera layout")
                data = memoryview(payload)
                planes = data[:sizes[0]], data[sizes[0]:sizes[0]+sizes[1]], data[sizes[0]+sizes[1]:]
                w, h = md["width"], md["height"]
                image = cammanager._square_crop_from_yuv_planes(w, h, max(0,(w-h)//2), h, *planes)
                if self._stop.wait(max(0., (deadline-time.monotonic_ns())*1e-9)):
                    return
                if row["source_ns"] is not None:
                    stamp = row["source_ns"] - self.old_boot_offset + boot_offset + translation
                    with self._buf_lock:
                        self.frame_buffer.append((stamp, *image))
                        self.ts_hist.append(stamp)
                self.released += 1
                self.lateness_ms.append((time.monotonic_ns()-deadline)*1e-6)
        except Exception as exc:
            self.capture_error = f"{type(exc).__name__}: {exc}"
        finally:
            self.done.set()

    def close(self):
        self._stop.set()
        if self.thread is not None:
            self.thread.join(2)
            if self.thread.is_alive():
                raise RuntimeError("Recorded camera reader did not stop")
