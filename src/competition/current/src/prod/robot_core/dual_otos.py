"""Combine timestamped rear-axle motion from two independent OTOS buses."""

from bisect import bisect_right
from collections import deque
import json
import math
import sys
from threading import Event, Lock, Thread
import time
from types import SimpleNamespace
from typing import NamedTuple

from . import otos_acquisition


MAX_READ_S = 0.015
MAX_SAMPLE_AGE_S = 0.030
MAX_STATUS_AGE_S = 0.075
MAX_PAIR_LAG_S = 0.012
MAX_SPEED_DIFFERENCE_MPS = 0.45
MAX_YAW_RATE_DIFFERENCE_DPS = 45.0
OPTICAL_INVALID = 0x40
GYRO_INVALID = 0x80


def secondary_calibration(args):
    """Use the mirrored mount unless the second sensor has its own profile."""
    if args.secondary_otos_profile:
        with open(args.secondary_otos_profile, encoding="utf-8") as source:
            profile = json.load(source)
        if profile["reference"] != "rear_axle_midpoint":
            raise ValueError("The secondary OTOS profile must reference the rear-axle midpoint")
        values = tuple(float(profile[key]) for key in (
            "offset_x_m", "offset_y_m", "offset_h_deg", "linear_scalar", "angular_scalar",
        ))
    else:
        values = (args.otos_offset_x, -args.otos_offset_y, -args.otos_offset_h, 1.0, 1.0)
    if not all(map(math.isfinite, values)) or min(values[3:]) <= 0:
        raise ValueError("The secondary OTOS calibration must be finite with positive scales")
    return dict(zip(("otos_offset_x", "otos_offset_y", "otos_offset_h",
                     "linear_scalar", "angular_scalar"), values))


class SensorSample(NamedTuple):
    reading: otos_acquisition.Reading
    gyro_ok: bool
    translation_ok: bool

    @property
    def stamp(self):
        return self.reading.completed


def rotate(x, y, angle_deg):
    angle = math.radians(angle_deg)
    cosine, sine = math.cos(angle), math.sin(angle)
    return cosine * x - sine * y, sine * x + cosine * y


def interpolate(a, b, stamp):
    """Interpolate an already calibrated device pose and speed to a shared time."""
    fraction = (stamp - a.stamp) / (b.stamp - a.stamp) if b.stamp > a.stamp else 0.
    x, y, heading = a.reading.position
    xx, yy, hh = b.reading.position
    position = (x + fraction * (xx - x), y + fraction * (yy - y),
                heading + fraction * math.remainder(hh - heading, 360.))
    velocity = tuple(v + fraction * (w - v) for v, w in zip(a.reading.velocity, b.reading.velocity))
    return position, velocity


class MotionDelta(NamedTuple):
    x: float
    y: float
    heading: float
    vx: float
    vy: float
    yaw_rate: float


def interval(samples, start, end):
    """Use only intervals bracketed by actual readings from this sensor."""
    first = bisect_right(samples, start, key=lambda sample: sample.stamp) - 1
    last = bisect_right(samples, end, key=lambda sample: sample.stamp) - 1
    if first < 0 or end > samples[-1].stamp:
        return None, False
    tail = min(last + (samples[last].stamp < end), len(samples) - 1)
    window = samples[first:tail + 1]
    if not all(sample.gyro_ok for sample in window) or any(
        b.stamp - a.stamp > MAX_SAMPLE_AGE_S for a, b in zip(window, window[1:])
    ):
        return None, False
    a, _ = interpolate(samples[first], samples[min(first + 1, tail)], start)
    b, v = interpolate(samples[last], samples[tail], end)
    dx, dy = rotate(b[0] - a[0], b[1] - a[1], -a[2])
    vx, vy = rotate(v[0], v[1], -b[2])
    return MotionDelta(dx, dy, math.remainder(b[2] - a[2], 360.), vx, vy, v[2]), all(
        sample.translation_ok for sample in window
    )


class DualOtosFusion:
    """Integrate a single local pose; switching devices never switches origins."""

    def __init__(self):
        self.stamp = None
        self.position = (0., 0., 0.)

    def _result(self, end, velocity, status, source):
        self.stamp = end
        # The interval between sensor reads was checked before fusion. This
        # synthetic reading carries the common measurement epoch, not an IO bracket.
        return otos_acquisition.Reading(end, end, self.position, velocity, None), status, source

    def update(self, now, histories):
        fresh = [(name, samples) for name, samples in histories
                 if samples and 0 <= now - samples[-1].stamp <= MAX_SAMPLE_AGE_S
                 and samples[-1].gyro_ok]
        if not fresh:
            return None
        latest = [samples[-1].stamp for _, samples in fresh]
        end = max(latest)
        if end - min(latest) <= MAX_PAIR_LAG_S:
            end = min(latest)
        if self.stamp is None:
            if not any(samples[-1].translation_ok for _, samples in fresh):
                return None
            return self._result(end, (0., 0., 0.), 0, "initialising")
        if end <= self.stamp:
            return None
        if end - self.stamp > MAX_SAMPLE_AGE_S:
            return self._result(end, (0., 0., 0.), GYRO_INVALID, "reacquiring")

        heading = []
        motion = []
        for name, samples in fresh:
            delta, translation_ok = interval(samples, self.stamp, end)
            if delta is not None:
                heading.append(delta)
                if translation_ok:
                    motion.append((name, delta))

        if not heading:
            # A sensor may have only just reconnected. Start a new common
            # interval, preserving the existing position and heading.
            return self._result(end, (0., 0., 0.), GYRO_INVALID, "reacquiring")
        if len(heading) == 2:
            a, b = heading
            elapsed = end - self.stamp
            if (abs(a.yaw_rate - b.yaw_rate) > MAX_YAW_RATE_DIFFERENCE_DPS
                    or abs(a.heading - b.heading) > max(0.8, MAX_YAW_RATE_DIFFERENCE_DPS * elapsed)):
                return self._result(end, (0., 0., 0.), GYRO_INVALID, "gyro disagreement")

        if len(motion) == 2:
            (_, a), (_, b) = motion
            elapsed = end - self.stamp
            if (math.hypot(a.vx - b.vx, a.vy - b.vy) > MAX_SPEED_DIFFERENCE_MPS
                    or math.hypot(a.x - b.x, a.y - b.y) > max(.006, MAX_SPEED_DIFFERENCE_MPS * elapsed)):
                motion = []

        x, y, angle = self.position
        status = 0
        if motion:
            source = "both" if len(motion) == 2 else motion[0][0]
            count = len(motion)
            dx, dy, delta_h, vx, vy, yaw_rate = (
                sum(delta[i] for _, delta in motion) / count for i in range(len(MotionDelta._fields))
            )
            dx, dy = rotate(dx, dy, angle)
        else:
            status, source = OPTICAL_INVALID, "heading only"
            dx = dy = vx = vy = 0.
            delta_h = sum(delta.heading for delta in heading) / len(heading)
            yaw_rate = sum(delta.yaw_rate for delta in heading) / len(heading)

        angle = math.remainder(angle + delta_h, 360.)
        self.position = (x + dx, y + dy, angle)
        vx, vy = rotate(vx, vy, angle)
        return self._result(end, (vx, vy, yaw_rate), status, source)


class SensorReader:
    """A blocked transaction on one bus cannot block the other reader."""

    def __init__(self, name, bus, args, stop):
        self.name, self.bus, self.args, self.stop = name, bus, args, stop
        self.samples = deque(maxlen=12)
        self.lock = Lock()
        self.initialized = Event()
        self.thread = Thread(target=self._run, name=f"OTOS {name}", daemon=True)

    def snapshot(self):
        with self.lock:
            return self.name, tuple(self.samples)

    def _run(self):
        import qwiic_i2c
        from curve_translation_quality import TranslationQuality

        error = None
        # Integrating increments lets reconnection preserve the board's origin.
        settings = SimpleNamespace(**(vars(self.args) | {"reset_tracking": False}))
        while not self.stop.is_set():
            bus_handle = None
            try:
                driver = qwiic_i2c.get_i2c_driver(iBus=self.bus)
                # Qwiic's Linux driver owns this smbus2 handle.
                bus_handle = getattr(driver, "_i2cbus", None)
                if bus_handle is None:
                    raise OSError(f"I²C adapter {self.bus} unavailable")
                sensor = otos_acquisition.setup(settings, i2c_driver=driver)
                # Only calibrate while the startup gate is closed. Later reads
                # and reconnects may occur while the car is moving.
                settings.calibrate_imu = False
                self.initialized.set()
                self._sample(sensor, TranslationQuality(timing_aware=True))
            except (OSError, RuntimeError, TypeError, ValueError) as exc:
                with self.lock:
                    self.samples.clear()
                if str(exc) != error:
                    error = str(exc)
                    print(f"OTOS {self.name}: {exc}", file=sys.stderr, flush=True)
            finally:
                self.initialized.set()
                if bus_handle is not None:
                    try:
                        bus_handle.close()
                    except OSError as exc:
                        print(f"OTOS {self.name} close: {exc}", file=sys.stderr, flush=True)
            if settings.calibrate_imu:
                # When the initial calibration did not succeed, keep this
                # device out of control until a new stationary launch.
                return
            self.stop.wait(.25)

    def _sample(self, sensor, quality):
        period = 1. / self.args.otos_rate
        deadline = time.monotonic()
        status_t, status = -math.inf, 0
        while not self.stop.is_set():
            if time.monotonic() - status_t >= .025:
                status = int(sensor.getStatus())
                status_t = time.monotonic()
            reading = otos_acquisition.read(sensor)
            values = (*reading.position, *reading.velocity)
            fresh = (0 <= reading.completed - reading.before <= MAX_READ_S
                     and 0 <= reading.completed - status_t <= MAX_STATUS_AGE_S)
            gyro_ok = fresh and not (status & GYRO_INVALID) and all(map(math.isfinite, values))
            if gyro_ok:
                sample = SimpleNamespace(t=reading.completed, x=values[0], y=values[1], h=values[2],
                                         vx=values[3], vy=values[4], vh=values[5],
                                         otos_status_raw=status, otos_status_read_s=status_t)
                translation_ok = quality.update(sample, reading.completed)["translation_used"]
            else:
                translation_ok = False
            with self.lock:
                self.samples.append(SensorSample(reading, gyro_ok, translation_ok))
            deadline = max(deadline + period, time.monotonic())
            self.stop.wait(max(0., deadline - time.monotonic()))


def run(args, stop, consume):
    settings = SimpleNamespace(**(vars(args) | args.secondary_otos_calibration))
    readers = (SensorReader("primary", 1, args, stop),
               SensorReader("secondary", args.secondary_otos_bus, settings, stop))
    fusion = DualOtosFusion()
    source = None
    for reader in readers:
        reader.thread.start()
    try:
        while not stop.is_set():
            if not all(reader.initialized.is_set() for reader in readers):
                stop.wait(.005)
                continue
            histories = [reader.snapshot() for reader in readers]
            output = fusion.update(time.monotonic(), histories)
            next_source = output[2] if output is not None else source
            if output is not None:
                reading, status, _ = output
                consume(reading, status, next_source)
            if next_source != source:
                print(f"OTOS motion source: {next_source}", flush=True)
                source = next_source
            stop.wait(.5 / args.otos_rate)
    finally:
        stop.set()
        for reader in readers:
            reader.thread.join(timeout=.35)
