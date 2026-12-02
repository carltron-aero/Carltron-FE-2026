"""Motor-inhibited sensor window executed on the Pi by the PC survey."""
import contextlib
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import threading
import time

from safety import install_guard, preflight
from sen0581 import Parser


DURATION = 2.0


def clock():
    return {"monotonic_ns": time.monotonic_ns(), "boottime_ns": time.clock_gettime_ns(time.CLOCK_BOOTTIME),
            "utc_ns": time.time_ns()}


def notify(event, **fields):
    print("CARLTRON " + json.dumps(dict(event=event, **fields)), file=sys.stderr, flush=True)


def portable(value):
    if value is None or isinstance(value, (str, bool, int, float)):
        return value
    if isinstance(value, (tuple, list)):
        return [portable(item) for item in value]
    return {"native_type": type(value).__name__, "repr": str(value)}


def depth_ports():
    by_id = sorted(Path("/dev/serial/by-id").glob("usb-SIPEED_*Meta_Sense_Lite*-if00-port0"))
    by_path = sorted(Path("/dev/serial/by-path").glob("*"))
    selected = {}
    for path in by_id + by_path:
        device = path.resolve()
        if device in selected or not re.fullmatch(r"ttyUSB[0-9]+", device.name):
            continue
        if path.parent.name != "by-id":
            info = subprocess.run(["udevadm", "info", "-q", "property", "-n", str(device)],
                                  capture_output=True, text=True, timeout=2, check=False)
            properties = dict(line.split("=", 1) for line in info.stdout.splitlines() if "=" in line)
            if (properties.get("ID_MODEL") != "SIPEED_Meta_Sense_Lite"
                    or properties.get("ID_USB_INTERFACE_NUM") != "00"):
                continue
        selected[device] = path
    return [{"path": str(path), "device": str(device)} for device, path in selected.items()]


def probe():
    result = {"ports": depth_ports()}
    try:
        result["motor_check"] = preflight()
        result["motor_inhibited"] = True
    except Exception as error:
        result.update(motor_inhibited=False, motor_check_error=str(error))
    result["lidar_active"] = subprocess.run(["systemctl", "is-active", "--quiet", "rplidar.service"],
                                             timeout=5).returncode == 0
    for name in ("libcamera", "rclpy", "serial", "cv2", "numpy"):
        try:
            __import__(name)
            result[name] = True
        except Exception as error:
            result[name] = str(error)
    return result


class Stream:
    def __init__(self, folder, name):
        self.data = (folder / (name + ".bin")).open("xb")
        self.journal = (folder / (name + ".jsonl")).open("x", encoding="utf-8")
        self.count = 0
        self.start = None
        self.end = None
        self.details = {}
        self.error = None
        self.ready = threading.Event()
        self.lock = threading.Lock()
        self.first_stamp = None
        self.last_stamp = None

    def write(self, stamp, payload, **meta):
        self.ready.set()
        with self.lock:
            if self.start is None or not self.start <= stamp < self.end:
                return
            row = dict(seq=self.count, received_monotonic_ns=stamp, offset=self.data.tell(),
                       bytes=sum(map(len, payload)), **meta)
            for block in payload:
                self.data.write(block)
            self.journal.write(json.dumps(row, allow_nan=False) + "\n")
            self.count += 1
            if self.first_stamp is None:
                self.first_stamp = stamp
            self.last_stamp = stamp

    def close(self):
        with self.lock:
            self.start = None
            self.data.close()
            self.journal.close()
        return dict(frames=self.count, error=self.error, details=self.details, first_ns=self.first_stamp,
                    last_ns=self.last_stamp)


def camera(stream, stop, profile):
    import cammanager

    def observe(request, buffer, planes, config, received_ns, published_ns=None):
        meta = {getattr(key, "name", str(key)): portable(value) for key, value in request.metadata.items()}
        source = meta.get("SensorTimestamp")
        if source is None:
            return
        state = buffer.metadata.status
        try:
            value = int(state)
        except (TypeError, ValueError):
            value = getattr(state, "value", 0 if "Success" in str(state) else None)
        if value != 0:
            return
        stream.write(received_ns, planes, control_metadata=meta, source_ns=source,
                     source_clock="Pi CLOCK_BOOTTIME/libcamera", frame_sequence=int(buffer.metadata.sequence),
                     width=config.size.width, height=config.size.height, stride=config.stride,
                     plane_lengths=[len(p) for p in planes], pixel_format=str(config.pixel_format),
                     colour_space=str(config.color_space))
    original_exposure = cammanager.EXPOSURE_USEC
    requested = dict(exposure_us=profile.get("exposure_us", original_exposure),
                     analog_gain=profile.get("analog_gain", cammanager.ANALOG_GAIN))
    cammanager.EXPOSURE_USEC = requested["exposure_us"]
    try:
        device = cammanager.CamManager(preview_on=False, debug_save_dir=None, debug_max_previews=0,
                                       frame_observer=observe, analog_gain=requested["analog_gain"])
    finally:
        cammanager.EXPOSURE_USEC = original_exposure
    try:
        config = device.cfg.at(0)
        stream.details = dict(width=config.size.width, height=config.size.height, stride=config.stride,
                              pixel_format=str(config.pixel_format), colour_space=str(config.color_space),
                              camera_profile_requested=requested)
        if (config.size.width, config.size.height) != (1100, 1100) or str(config.pixel_format) != "YUV420":
            raise RuntimeError("The competition 1100 × 1100 YUV420 format did not negotiate")
        while not stop.wait(.05):
            if device.capture_error:
                raise RuntimeError(device.capture_error)
    finally:
        device.close()


def lidar(stream, stop):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import LaserScan

    def receive(scan):
        received = time.monotonic_ns()
        cdr = serialize_message(scan)
        stamp = scan.header.stamp
        stream.write(received, (cdr,), source_ns=stamp.sec*1_000_000_000 + stamp.nanosec,
                     source_clock="Pi ROS clock", ros_now_ns=node.get_clock().now().nanoseconds,
                     range_count=len(scan.ranges), scan_time_s=scan.scan_time, time_increment_s=scan.time_increment)

    rclpy.init(args=[])
    node = Node("carltron_obstacle_bench", enable_rosout=False, start_parameter_services=False)
    try:
        qos = QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(LaserScan, "/scan", receive, qos)
        stream.details = {"topic": "/scan", "type": "sensor_msgs/msg/LaserScan", "encoding": "ROS2 CDR"}
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=.08)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def depth(stream, stop, device):
    import serial
    parser = Parser()
    with serial.Serial(port=device, baudrate=3_000_000, timeout=.05, write_timeout=.3, exclusive=True) as port:
        # A cold-booted module may ignore commands without the initial
        # serial-open transition. Keep the control lines low during capture.
        port.dtr = port.rts = False

        def send(command):
            payload = (command + "\r").encode("ascii")
            if port.write(payload) != len(payload):
                raise OSError("Incomplete SEN0581 command")

        def read_unit():
            send("AT+UNIT?")
            deadline = time.monotonic() + .45
            response = bytearray()
            while time.monotonic() < deadline:
                response.extend(port.read(min(max(port.in_waiting, 1), 65536)))
                match = re.search(rb"\+UNIT[=:][ \t]*(\d+)\r?\n", response)
                if match:
                    return int(match[1]), match[0].decode("ascii").strip()
            return None, response[:160].decode("ascii", errors="replace").strip()

        port.reset_input_buffer()
        try:
            for command in ("AT+DISP=1", "AT+BINN=1", "AT+UNIT=0", "AT+FPS=19", "AT+ISP=1"):
                send(command)
                if stop.wait(.12):
                    return
                port.read(min(port.in_waiting, 65536))
            unit, reply = read_unit()
            if unit is None:
                unit, reply = read_unit()
            stream.details.update(unit_confirmed=unit == 0, unit_response=reply, actual_unit=unit)
            send("AT+DISP=2")
            stream.details.update(port=device, requested_unit=0, requested_fps=19, native_transport="USB packet")
            while not stop.is_set():
                data = port.read(min(max(port.in_waiting, 1), 65536))
                if not data:
                    continue
                stamp = time.monotonic_ns()
                for frame in parser.feed(data):
                    if frame.width != 100 or frame.height != 100:
                        continue
                    stream.write(stamp, (frame.packet,), frame_id=frame.frame_id, width=frame.width,
                                 height=frame.height, exposure_code=frame.exposure_code)
        finally:
            stream.details.update(accepted_packets=parser.accepted, bad_packets=parser.bad_packets)
            send("AT+DISP=1")


def camera_profile(options):
    profile = options.get("camera_profile", {})
    if not isinstance(profile, dict) or profile.keys() - {"exposure_us", "analog_gain"}:
        raise ValueError("Expected an exposure and/or gain camera profile")
    if "exposure_us" in profile and (type(profile["exposure_us"]) is not int
                                     or not 1000 <= profile["exposure_us"] <= 33000):
        raise ValueError("Exposure must be 1000–33000 µs")
    if "analog_gain" in profile and (type(profile["analog_gain"]) not in (int, float)
                                      or not 1 <= profile["analog_gain"] <= 14):
        raise ValueError("Requested analogue gain must be 1–14")
    return profile


def collect(folder, selection, profile=None):
    before = preflight(allow_active_brake=False)
    if subprocess.run(["systemctl", "is-active", "--quiet", "rplidar.service"], timeout=5).returncode:
        raise RuntimeError("The existing LiDAR service is inactive")
    known = {row["path"]: row["device"] for row in depth_ports()}
    if (not selection or set(selection) - {"right", "left"} or not set(selection.values()) <= known.keys()
            or len({known[p] for p in selection.values()}) != len(selection)):
        raise ValueError("Choose distinct connected depth camera ports")
    tasks = {"rgb": (camera, (profile or {},)), "lidar": (lidar, ())}
    tasks.update({f"depth-{side}": (depth, (device,)) for side, device in selection.items()})
    streams = {name: Stream(folder, name) for name in tasks}
    stop = threading.Event()

    def work(name, worker, args):
        source = streams[name]
        try:
            worker(source, stop, *args)
        except BaseException as error:
            source.error = f"{type(error).__name__}: {error}"

    threads = [threading.Thread(target=work, args=(name, *task), daemon=True) for name, task in tasks.items()]
    for thread in threads:
        thread.start()
    failure = None
    start = end = None
    try:
        ready_deadline = time.monotonic() + 10
        while not all(s.ready.is_set() for s in streams.values()):
            if any(s.error for s in streams.values()) or time.monotonic() >= ready_deadline:
                raise RuntimeError("Sensor warm-up failed: " + ", ".join(
                    f"{k}: {s.error or 'no frames'}" for k, s in streams.items() if not s.ready.is_set() or s.error))
            time.sleep(.05)
        time.sleep(.6)
        start = time.monotonic_ns() + 250_000_000
        end = start + int(DURATION*1e9)
        for stream in streams.values():
            with stream.lock:
                stream.start, stream.end = start, end
        notify("window", start_ns=start, end_ns=end, clock=clock())
        while time.monotonic_ns() < end:
            time.sleep(.02)
        notify("window_end", clock=clock())
    except Exception as error:
        failure = str(error)
    finally:
        stop.set()
        for thread in threads:
            thread.join(timeout=3)
    summary = {name: stream.close() for name, stream in streams.items()}
    after = None
    try:
        after = preflight()
    except Exception as error:
        failure = failure or str(error)
    unchanged = after is not None and before["pwm_before"] == after["pwm_before"]
    safe = all(not thread.is_alive() for thread in threads) and unchanged
    files = {}
    for path in sorted(folder.iterdir()):
        with path.open("rb") as input_file:
            files[path.name] = {"bytes": path.stat().st_size, "sha256": hashlib.file_digest(input_file, "sha256").hexdigest()}
    return dict(schema=1, duration_s=DURATION, start_ns=start, end_ns=end, source_clock=clock(),
                boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                streams=summary, error=failure, motor_check_unchanged=safe, before=before, after=after, files=files)


def main(options):
    install_guard()
    if options["probe"]:
        print(json.dumps(probe()), flush=True)
        return
    if shutil.disk_usage("/dev/shm").free < 150*1024**2:
        raise RuntimeError("Pi needs 150 MiB free in /dev/shm for the native camera frames")
    output = sys.stdout.buffer
    with tempfile.TemporaryDirectory(prefix="obstacle-bench-", dir="/dev/shm") as path:
        folder = Path(path)
        with contextlib.redirect_stdout(sys.stderr):
            try:
                report = collect(folder, options["depth"], camera_profile(options))
            except Exception as error:
                report = dict(schema=1, error=str(error), streams={}, motor_check_unchanged=False, files={})
            (folder/"capture.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
        with tarfile.open(fileobj=output, mode="w|") as archive:
            for member in sorted(folder.iterdir()):
                archive.add(member, arcname=member.name, recursive=False)

