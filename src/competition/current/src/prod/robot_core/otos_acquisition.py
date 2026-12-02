"""OTOS reads and the optional sensor-only process used by the competition adapter."""

import json
import math
import socket
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from typing import NamedTuple


class Reading(NamedTuple):
    before: float
    completed: float
    position: tuple
    velocity: tuple
    acceleration: tuple | None


def wait_for_imu_rest(sensor):
    """Wait for a short still window before starting a new IMU bias estimate."""
    since = None
    while True:
        reading = read(sensor)
        vx, vy, yaw_rate = reading.velocity
        if math.hypot(vx, vy) <= .035 and abs(yaw_rate) <= 5.:
            if since is None:
                since = reading.completed
            elif reading.completed-since >= .30:
                return
        else:
            since = None
        time.sleep(.025)


def setup(args, *, i2c_driver=None):
    import qwiic_otos

    def unit(name):
        if hasattr(qwiic_otos, name):
            return getattr(qwiic_otos, name)
        return getattr(qwiic_otos.QwiicOTOS, name)

    def require(result, name):
        if result is False:
            raise RuntimeError(f"{name} failed")

    sensor = (qwiic_otos.QwiicOTOS() if i2c_driver is None
              else qwiic_otos.QwiicOTOS(i2c_driver=i2c_driver))
    if not sensor.is_connected():
        raise RuntimeError("OTOS not connected")
    if not sensor.begin():
        raise RuntimeError("OTOS begin() failed")
    require(sensor.setLinearUnit(unit("kLinearUnitMeters")), "setLinearUnit()")
    require(sensor.setAngularUnit(unit("kAngularUnitDegrees")), "setAngularUnit()")
    require(sensor.setOffset(qwiic_otos.Pose2D(args.otos_offset_x, args.otos_offset_y, args.otos_offset_h)), "setOffset()")
    require(sensor.setLinearScalar(args.linear_scalar), "setLinearScalar()")
    require(sensor.setAngularScalar(args.angular_scalar), "setAngularScalar()")
    if args.calibrate_imu:
        if getattr(args, "stationary_imu_calibration", False):
            print("Waiting for OTOS to settle before IMU calibration.", flush=True)
            wait_for_imu_rest(sensor)
        print("Keep robot still: calibrating OTOS IMU...", flush=True)
        started = time.monotonic()
        require(sensor.calibrateImu(), "calibrateImu()")
        print(f"OTOS IMU calibration complete in {time.monotonic()-started:.3f} s.", flush=True)
    if args.reset_tracking:
        require(sensor.resetTracking(), "resetTracking()")
        require(sensor.setPosition(qwiic_otos.Pose2D(0., 0., 0.)), "setPosition()")
    return sensor


def read(sensor):
    before = time.monotonic()
    acceleration = None
    try:
        position, velocity, acceleration = sensor.getPosVelAcc()
    except Exception:
        position = sensor.getPosition()
        velocity = sensor.getVelocity()
    completed = time.monotonic()

    def values(pose):
        return float(pose.x), float(pose.y), float(pose.h)

    return Reading(before, completed, values(position), values(velocity),
                   values(acceleration) if acceleration is not None else None)


def start_process(args):
    config = {key: getattr(args, key) for key in (
        "otos_offset_x", "otos_offset_y", "otos_offset_h", "linear_scalar", "angular_scalar",
        "calibrate_imu", "reset_tracking", "otos_rate",
    )}
    config["stationary_imu_calibration"] = getattr(args, "stationary_imu_calibration", False)
    receiver, sender = socket.socketpair(type=socket.SOCK_SEQPACKET)
    try:
        with sender:
            # Limit outstanding records to keep a stalled consumer from accumulating stale feedback.
            sender.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8192)
            process = subprocess.Popen(
                [sys.executable, "-B", str(Path(__file__).resolve()), str(sender.fileno()), json.dumps(config)],
                pass_fds=(sender.fileno(),),
            )
    except BaseException:
        receiver.close()
        raise
    return process, receiver


class SampleWriter:
    def __init__(self, connection):
        self.connection = connection
        self.sequence = 0
        self.pending_status = 0

    def send(self, reading, status, status_t, entered, checked_status):
        self.sequence += 1
        packet = (self.sequence, reading, status, status_t, self.pending_status,
                  entered, checked_status, time.monotonic())
        try:
            self.connection.send(json.dumps(packet, separators=(",", ":")).encode())
        except BlockingIOError:
            self.pending_status |= status & 0xC2
        else:
            self.pending_status = 0


def run_reader(connection, args):
    connection.setblocking(False)
    sensor = setup(args)
    print("OTOS telemetry started (acquisition process)", flush=True)
    writer = SampleWriter(connection)
    period = 1. / args.otos_rate
    deadline = time.monotonic()
    status_t, status = None, 0
    while True:
        entered = time.monotonic()
        checked_status = status_t is None or entered-status_t >= .025
        try:
            if checked_status:
                status = int(sensor.getStatus())
                status_t = time.monotonic()
            reading = read(sensor)
        except Exception as exc:
            print(f"OTOS read failed: {exc}", file=sys.stderr, flush=True)
            time.sleep(.25)
        else:
            try:
                writer.send(reading, status, status_t, entered, checked_status)
            except (BrokenPipeError, ConnectionResetError):
                return
        deadline += period
        delay = deadline-time.monotonic()
        if delay > 0:
            time.sleep(delay)
        else:
            deadline = time.monotonic()


if __name__ == "__main__":
    with socket.socket(fileno=int(sys.argv[1])) as endpoint:
        run_reader(endpoint, SimpleNamespace(**json.loads(sys.argv[2])))
