"""Native observation adapters shared by live capture and replay. No device imports."""
from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
from contextlib import nullcontext
import json
import math
from pathlib import Path
import struct
import threading
import time

from session import Session, encode_metadata, save_json_new


def portable(value):
    """Preserve unsupported native metadata as typed text, never silently drop it."""
    if value is None or isinstance(value, (str, int, bool)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else {"float": repr(value)}
    if isinstance(value, (tuple, list)):
        return [portable(v) for v in value]
    if isinstance(value, dict):
        return {str(k): portable(v) for k, v in value.items()}
    return {"native_type": type(value).__name__, "repr": str(value)}


def clock_sample():
    before = time.monotonic_ns()
    result = {"realtime_ns": time.time_ns(), "perf_counter_ns": time.perf_counter_ns()}
    if hasattr(time, "CLOCK_BOOTTIME"):
        result["boottime_ns"] = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    result.update(monotonic_before_ns=before, monotonic_after_ns=time.monotonic_ns())
    return result


def pose_values(pose):
    return [float(pose.x), float(pose.y), float(pose.h)]


def frame_status_code(status):
    try:
        return int(status)
    except (TypeError, ValueError):
        code = getattr(status, "value", None)
        return 0 if code is None and "Success" in str(status) else code


class I2CReadTap:
    """Forward the existing bus transaction exactly once and retain native read bytes."""
    def __init__(self, driver, address, register, bus_lock=None):
        self.driver, self.address, self.register = driver, address, register
        self.bus_lock = bus_lock
        self.burst = None

    def __getattr__(self, name):
        return getattr(self.driver, name)

    def read_block(self, address, register, length):
        requested = time.monotonic_ns()
        with self.bus_lock if self.bus_lock is not None else nullcontext():
            before = time.monotonic_ns()
            result = self.driver.read_block(address, register, length)
            after = time.monotonic_ns()
        if address == self.address and register == self.register and length in (18, 36):
            self.burst = {"raw": bytes(result), "before_ns": before, "after_ns": after,
                          "register": register, "requested_bytes": length, "bus_lock_wait_ns": before-requested}
        return result


@dataclass(frozen=True)
class OtosObservation:
    pose_t: float
    position: tuple
    velocity: tuple
    acceleration: tuple


def read_otos(otos, recorder=None):
    """Same driver conversion as production; no calibration, reset or extra sensor poll."""
    tap = getattr(otos, "_i2c", None)
    if recorder is not None and not isinstance(tap, I2CReadTap):
        tap = I2CReadTap(tap, otos.address, otos.kRegPosXL)
        otos._i2c = tap
    if isinstance(tap, I2CReadTap):
        tap.burst = None
    before = time.monotonic_ns()
    try:
        pos, vel, acc = otos.getPosVelAcc()
        after = time.monotonic_ns()
        sample = OtosObservation(after/1e9, tuple(pose_values(pos)), tuple(pose_values(vel)), tuple(pose_values(acc)))
        if recorder:
            burst = tap.burst
            if burst is None:
                recorder.fault("otos", "Native driver burst was not observed")
            else:
                recorder.submit("otos", burst["raw"], received_ns=before, source_clock="OTOS:no_exposed_sample_clock",
                    metadata={"pose_t": sample.pose_t, "position_m_deg": sample.position,
                        "velocity_mps_dps": sample.velocity, "acceleration_mps2_dps2": sample.acceleration,
                        **{k: v for k, v in burst.items() if k != "raw"}, "read_completed_ns": after})
        return sample
    except Exception as e:
        if recorder:
            recorder.event("sensor_read_error", sensor="otos", message=f"{type(e).__name__}: {e}", read_started_ns=before)
        raise


class ObservationRecorder:
    def __init__(self, directory, *, context, camera=False, encoder=False, bno=False,
                 min_free_bytes=2*1024**3, camera_quota_bytes=2*1024**3, camera_queue_bytes=32*1024**2,
                 camera_writer="thread", execution_trace=False, stream_quota_bytes=128*1024**2,
                 camera_compression='none',encoder_queue_bytes=4*1024**2,encoder_chunk_bytes=64*1024**2,
                 camera_only=False, camera_overlap_sync=False):
        if camera_writer not in {"thread", "shared_memory_process"}:
            raise ValueError("Unknown camera writer backend")
        if camera_compression not in ('none','zlib-1','zstd-1','zstd-delta-1') or camera_writer=='thread' and camera_compression!='none':
            raise ValueError('Lossless camera compression requires the separate native writer process')
        self.drain_timeout_s = 45
        streams = {name: {"role": role, "format": fmt, "writer": {
            "queue_bytes": 4*1024**2, "quota_bytes": stream_quota_bytes, "min_free_bytes": min_free_bytes}}
            for name, role, fmt in [("otos", "sensor", "OTOS PVA register burst + driver conversion"),
                ("lidar", "sensor", "ROS2 CDR sensor_msgs/msg/LaserScan"),
                ("events", "diagnostic", "JSON event"), ("clocks", "diagnostic", "JSON clock bracket"),
                ("estimator", "diagnostic", "JSON estimator application/result trace")]}
        # Passive acquisition need not execute an estimator. Empty diagnostics
        # remain explicit and do not invalidate otherwise complete sensor bytes.
        streams['estimator']['required'] = False
        if camera_only:
            if not camera or bno or encoder or execution_trace:
                raise ValueError("Camera-only recording requires just the camera")
            streams = {key: streams[key] for key in ("events", "clocks")}
        if execution_trace:
            streams['execution'] = {'role': 'diagnostic', 'format': 'JSON parent clock reads and inert typed worker boundaries v1',
                'writer': {'queue_bytes': 8*1024**2, 'quota_bytes': 256*1024**2, 'min_free_bytes': min_free_bytes}}
        if camera:
            streams["camera"] = {"role": "sensor", "format": "Native mapped YUV420 planes with original padding",
                "backend": camera_writer,
                "writer": {"queue_bytes": camera_queue_bytes, "quota_bytes": camera_quota_bytes,
                           "chunk_bytes": 128*1024**2, "min_free_bytes": min_free_bytes}}
            if camera_writer=='shared_memory_process':
                streams['camera']['writer'].update(compression=camera_compression, overlap_sync=camera_overlap_sync)
        if encoder:
            streams["encoder"] = {"role": "sensor", "format": "JSON initial/edge/final input events",
                "writer": {"queue_bytes": encoder_queue_bytes, "chunk_bytes":encoder_chunk_bytes,
                    "quota_bytes":stream_quota_bytes,"min_free_bytes": min_free_bytes}}
        if bno:
            streams["bno"] = {"role": "sensor", "format": "Native SHTP packet and host receipt bracket",
                "writer": {"queue_bytes": 4*1024**2, "min_free_bytes": min_free_bytes}}
            streams["bno_io"] = {"role": "diagnostic", "format": "BNO-only native TX/header/full-read transactions, never replayed to hardware",
                "writer": {"queue_bytes": 4*1024**2, "min_free_bytes": min_free_bytes}}
        self.session = Session(directory, streams=streams, context=portable(context),
                               clock_domain="robot:CLOCK_MONOTONIC:"+context.get("boot_id", "unknown"))
        self.locks = {name: threading.Lock() for name in streams}
        self.capture_faults = []
        self.sensor_sequence_gaps = []
        self.last_camera_sequence = None
        self.callback_ns = Counter()
        self.event("capture_created")
        self.clock()

    @property
    def worker_pids(self):
        return [writer.pid for writer in self.session.writers.values() if getattr(writer, "pid", None)]

    def fault(self, sensor, message):
        self.capture_faults.append({"sensor": sensor, "message": str(message), "monotonic_ns": time.monotonic_ns()})

    def submit(self, stream, payload, *, received_ns, source_ns=None,
               source_clock="not_exposed", metadata=None, available_ns=None):
        try:
            fields = portable(metadata or {})
            with self.locks[stream]:
                accepted = self.session.writers[stream].submit(source_ns=source_ns, source_clock=source_clock,
                    received_ns=received_ns, available_ns=available_ns or time.monotonic_ns(),
                    payload=payload, metadata=fields)
            if not accepted:
                self.fault(stream, "Recorder rejected a submitted observation")
            return accepted
        except Exception as e:
            self.fault(stream, f"{type(e).__name__}: {e}")
            return False

    def event(self, kind, **fields):
        now = time.monotonic_ns()
        return self.submit("events", encode_metadata(portable({"kind": kind, **fields})), received_ns=now)

    def clock(self):
        row = clock_sample()
        return self.submit("clocks", encode_metadata(row), received_ns=row["monotonic_before_ns"],
                           available_ns=row["monotonic_after_ns"])

    def estimator(self, kind, *, at_ns, **fields):
        return self.submit("estimator", encode_metadata(portable({"kind": kind, **fields})), received_ns=at_ns)

    def lidar(self, scan, raw_cdr, received_ns, ros_now_ns):
        source = scan.header.stamp.sec*1000000000 + scan.header.stamp.nanosec
        return self.submit("lidar", raw_cdr, received_ns=received_ns, source_ns=source, source_clock="robot:ROS_time",
            metadata={"ros_now_ns": ros_now_ns, "range_count": len(scan.ranges),
                      "intensity_count": len(scan.intensities), "clock_probe": clock_sample()})

    def camera(self, request, framebuffer, planes, configuration, received_ns, published_ns=None):
        start = time.monotonic_ns()
        try:
            metadata = {getattr(key, "name", str(key)): portable(value) for key, value in request.metadata.items()}
            source_ns = metadata.get("SensorTimestamp")
            lengths = [len(plane) for plane in planes]
            frame_md = framebuffer.metadata
            status = frame_md.status
            status_code = frame_status_code(status)
            sequence = int(frame_md.sequence)
            if self.last_camera_sequence is not None and sequence != self.last_camera_sequence+1:
                self.sensor_sequence_gaps.append({"sensor": "camera", "previous": self.last_camera_sequence, "next": sequence})
            self.last_camera_sequence = sequence
            # The native success value is 0. Enum display names are not a
            # reliable ABI/health check; retain both numeric and rendered forms.
            # This installed libcamera adds FrameStartup=3, but its Python enum
            # registration omits that name. Source framebuffer.h/.cpp establish
            # valid metadata with unusable startup image parameters, not lost data.
            if status_code == 3:
                self.callback_ns["camera_startup_frames"] += 1
            elif status_code != 0:
                self.fault("camera", f"Frame status {status}, code={status_code}, request={request.status if hasattr(request, 'status') else 'unavailable'}")
            if sequence % getattr(self, "camera_record_stride", 1):
                self.callback_ns["camera_intentional_skip"] += 1
                return
            fields = {"control_metadata": metadata, "request_sequence": int(request.sequence),
                    "frame_sequence": sequence, "buffer_timestamp_ns": int(frame_md.timestamp),
                    "frame_status": str(status), "frame_status_code": status_code,
                    "startup_frame": status_code == 3, "image_parameters_usable": status_code == 0,
                    "request_status": str(getattr(request, "status", None)), "plane_lengths": lengths,
                    "plane_bytes_used": [int(p.bytes_used) for p in frame_md.planes],
                    "width": int(configuration.size.width), "height": int(configuration.size.height),
                    "stride": int(configuration.stride), "pixel_format": str(configuration.pixel_format),
                    "color_space": str(configuration.color_space)}
            source_clock = "robot:CLOCK_BOOTTIME:libcamera_SensorTimestamp"
            window = getattr(self, 'image_window', None)
            if window is not None:
                window.frame(planes, fields, received_ns=received_ns, source_ns=source_ns,
                    source_clock=source_clock, available_ns=published_ns or time.monotonic_ns())
                return
            writer = self.session.writers["camera"]
            if hasattr(writer, "submit_planes"):
                with self.locks["camera"]:
                    accepted = writer.submit_planes(planes=planes, received_ns=received_ns, source_ns=source_ns,
                        source_clock=source_clock, available_ns=published_ns or time.monotonic_ns(),
                        metadata=portable(fields), copy_timestamp_field="copy_completed_ns")
                if not accepted:
                    self.fault("camera", "Shared native recorder rejected a submitted frame")
            else:
                # Own all mapped bytes before buffer reuse; original padding remains.
                payload = b"".join(bytes(plane) for plane in planes)
                fields["copy_completed_ns"] = time.monotonic_ns()
                self.submit("camera", payload, received_ns=received_ns, source_ns=source_ns,
                    source_clock=source_clock, available_ns=published_ns, metadata=fields)
        except Exception as e:
            self.fault("camera", f"{type(e).__name__}: {e}")
        finally:
            self.callback_ns["camera_count"] += 1
            self.callback_ns["camera_total"] += time.monotonic_ns()-start
            self.callback_ns["camera_max"] = max(self.callback_ns["camera_max"], time.monotonic_ns()-start)

    def close(self):
        window = getattr(self, 'image_window', None)
        if window is not None:
            window.close(timeout_s=self.drain_timeout_s)
        self.clock()
        self.event("capture_closing", capture_faults=self.capture_faults, sequence_gaps=self.sensor_sequence_gaps)
        completion = self.session.close(timeout_s=self.drain_timeout_s)
        quality = {"recorder_complete": completion["complete"], "capture_faults": self.capture_faults,
            "sensor_sequence_gaps": self.sensor_sequence_gaps, "callback_ns": dict(self.callback_ns),
            "complete_observation_capture": completion["complete"] and not self.capture_faults and not self.sensor_sequence_gaps}
        if window is not None:
            quality['image_selection'] = window.report()
            quality['selected_observation_capture_complete'] = quality['complete_observation_capture']
            quality['complete_observation_capture'] = False
        declared_selection = getattr(self, 'declared_image_selection', None)
        if declared_selection is not None:
            quality['image_selection'] = declared_selection
            quality['selected_observation_capture_complete'] = quality['complete_observation_capture']
            quality['complete_observation_capture'] = False
        path = self.session.directory/"capture-quality.json"
        save_json_new(path, quality)
        return quality
