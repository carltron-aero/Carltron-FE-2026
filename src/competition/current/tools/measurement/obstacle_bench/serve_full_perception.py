"""Serve every recorded camera frame and LiDAR sweep from the inner-F run."""

import argparse
from bisect import bisect_right
import csv
from dataclasses import dataclass
from datetime import datetime, timezone
from functools import lru_cache, partial
import gzip
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import math
from pathlib import Path
import re
import tarfile
from threading import Lock
from urllib.parse import parse_qs, urlsplit

import numpy as np

from causal_pose import CausalPose
from accepted_lidar_geometry import registered_rays
from export_perception_inspector import depth_neighbourhood, encode, rgb_height_guides, trace_depth, trace_lidar, trace_rgb
from localization_pose_trace import TRACE_NAME
from depth_slot_cluster import slot_cluster
from score_survey_frames import (LENS, clock_offset, cv2, depth_at, depth_column, depth_projection, nearest, pose_at, rays_at,
                                read_depth, read_pose, read_records, rgb_from_record, rotation, slots)
from session import HEADER, MAGIC, MAX_METADATA, MAX_PAYLOAD
from sign_height_observation import rgb_sample_visibility
from sparse_camera_colour import NativeRGBGrid
from slot_evidence import (DEPTH_HISTORY_S, LIDAR_HISTORY_S, RGB_HISTORY_S,
                           colour_confirmation, lidar_roi, presence_and_height)
from survey_floor_contrast import floor_contrast
from survey_perception_models import LENS_HEIGHT, U, V, decode, dynamic_floor


FLOOR_MODELS = {"packet": "Packet fit", "accumulated": "Run history",
                "slow_plus_recent": "Run history + recent floor", "slow_plus_near": "Run history + last second"}


@dataclass(frozen=True)
class CameraRecord:
    stamp: float
    available: float
    offset: int
    sequence: int


def camera_index(archive, members):
    frames = [(name, member) for name, member in sorted(members.items())
              if re.fullmatch(r"onboard-camera/camera-\d+\.ctr", name)]
    if not frames:
        return []
    clock_samples = [row["boottime_ns"]-(row["monotonic_before_ns"]+row["monotonic_after_ns"])/2
                     for name, member in members.items() if name.startswith("onboard-camera/clocks-")
                     and name.endswith(".ctr") for _, payload in read_records(archive.extractfile(member))
                     if "boottime_ns" in (row := json.loads(payload))]
    if not clock_samples:
        raise ValueError("The archive lacks RGB clock calibration")
    clock = np.median(clock_samples)
    index = []
    for name, member in frames:
        with archive.extractfile(member) as records, archive.extractfile(members[name+".index.jsonl"]) as entries:
            for entry in map(json.loads, entries):
                records.seek(entry["offset"])
                signature, metadata, payload, _ = HEADER.unpack(records.read(HEADER.size))
                if signature != MAGIC or metadata > MAX_METADATA or payload > MAX_PAYLOAD:
                    raise ValueError(f"Invalid indexed RGB record in {name}")
                header = json.loads(records.read(metadata))
                index.append(CameraRecord(float((header["source_ns"]-clock)/1e9), entry["available_ns"]/1e9,
                                          member.offset_data+entry["offset"], entry["seq"]))
    return sorted(index, key=lambda record: (record.stamp, record.sequence))


def sweep_index(archive, members, offset_s):
    sweeps = []
    for name, member in sorted(members.items()):
        if not re.fullmatch(r"acquisition_\d+\.npz", name):
            continue
        # The records come from this survey's local integrity-checked archive.
        with np.load(io.BytesIO(archive.extractfile(member).read()), allow_pickle=True) as chunk:
            for row in chunk["frames"]:
                if row["stream"] != "lidar_ros":
                    continue
                stamped = bool(row["ros_now_s"] and row["header_stamp_ns"])
                start = (row["received_t"]+(row["header_stamp_ns"]/1e9-row["ros_now_s"])+offset_s
                         if stamped else row["received_t"]-row["scan_time"]/2)
                sweeps.append((start+row["scan_time"]/2, start, row, stamped))
    return sorted(sweeps, key=lambda sweep: sweep[0])


def captured_inputs(archive, members):
    binary = members["shadow/inputs.bin"]
    camera, metadata, depth, raw_sweeps, accepted = [], {}, {"left": [], "right": []}, [], {}
    with archive.extractfile(binary) as frames, archive.extractfile(members["shadow/inputs.jsonl"]) as index:
        for event in map(json.loads, index):
            source, meta, offset, size = (event[k] for k in ("source", "metadata", "offset", "size"))
            if offset < 0 or size <= 0 or offset+size > binary.size:
                raise ValueError("Invalid detector input index")
            absolute = binary.offset_data+offset
            if source == "rgb":
                camera.append(CameraRecord(meta["capture"], event["available_s"], absolute, event["sequence"]))
                metadata[absolute] = (meta, size)
                continue
            if source == "accepted_lidar" and not event["yielded"]:
                continue
            frames.seek(offset)
            payload = frames.read(size)
            if source in depth:
                depth[source].append((meta, payload))
            elif source == "accepted_lidar":
                accepted[meta["scan_receipt"]] = meta, payload
            elif source == "lidar":
                ranges = np.frombuffer(payload, dtype="<f4")
                start = meta["capture"]
                midpoint = start+(len(ranges)-1)*meta["time_increment"]/2
                raw_sweeps.append((midpoint, start, dict(meta, ranges=ranges, received_t=meta["received"]), True))
    streams = {}
    for side, packets in depth.items():
        buffered, stamps, rows = bytearray(), [], []
        for meta, payload in sorted(packets, key=lambda row: row[0]["received"]):
            stamps.append(meta["received"])
            rows.append(dict(frame_id=meta["frame_id"], offset=len(buffered), bytes=len(payload)))
            buffered.extend(payload)
        streams[side] = stamps, rows, bytes(buffered)
    return (sorted(camera, key=lambda r: (r.stamp, r.sequence)), sorted(raw_sweeps, key=lambda r: r[0]),
            streams, metadata, accepted)


def trajectory(rows):
    rows = np.asarray(rows).reshape(-1, 4)
    _, index = np.unique(rows[:, 0], return_index=True)
    return rows[index]


def steering_trajectory(archive, members, *, causal=False):
    member = next((m for name, m in members.items()
                   if name.startswith("robot/") and name.endswith("/drive_debug_commands.csv") and m.size), None)
    if member is None:
        return CausalPose([]) if causal else trajectory([])
    rows = []
    with io.TextIOWrapper(archive.extractfile(member), encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            if (row.get("steering_tracking") != "fast" or row.get("actuation_allowed") != "1"
                    or row.get("reason") != "ok" or row.get("steering_tracking_rejection")):
                continue
            keys = ("steering_tracking_pose_t", "steering_tracking_x_m", "steering_tracking_y_m",
                    "steering_tracking_heading_deg", "steering_tracking_map_age_s", "steering_tracking_xy_sigma_m")
            if not all(row.get(key) for key in keys):
                continue
            t, x, y, heading, age, sigma = (float(row[key]) for key in keys)
            if all(map(math.isfinite, (t, x, y, heading, age, sigma))) and 0 <= age <= .175 and 0 <= sigma <= .080:
                pose = (x+1.5, y+1.5, math.radians(heading))
                if causal:
                    if row.get("trace_ready_t") and math.isfinite(ready := float(row["trace_ready_t"])):
                        rows.append((t, max(t, ready), *pose))
                else:
                    rows.append((t, *pose))
    return CausalPose(rows) if causal else trajectory(rows)


def localization_trajectory(archive, member):
    rows, invalid = [], []
    with archive.extractfile(member) as stream:
        for line in stream:
            record = json.loads(line)
            available = float(record["available_s"])
            if record["qualified"]:
                rows.append((record["pose_s"], available, record["x_m"], record["y_m"], record["yaw_rad"]))
            else:
                invalid.append(available)
    return CausalPose(rows, invalid=sorted(invalid))


def largest_gap(poses, begin, end):
    interior = poses[(poses[:, 0] > begin) & (poses[:, 0] < end), 0]
    return np.diff(np.r_[begin, interior, end]).max()


def raw_sweep(row):
    values = np.asarray(row["ranges"])
    good = np.flatnonzero(np.isfinite(values) & (values >= row["range_min"]) & (values <= row["range_max"]))
    angle = row["angle_min"] + good*row["angle_increment"]
    points = np.column_stack((np.cos(angle), np.sin(angle))) * values[good, None]
    points += [.0975, 0.]
    return dict(reference="robot", points=encode(np.round(points*1000).clip(-32768, 32767).astype("<i2")))


class Recording:
    def __init__(self, folder, analysis, calibration, *, depth_lag_ms=0., rgb_projection="wall", floor_history=None,
                 pose_source="reference", lidar_offset_ms=None, search_all_slots=False):
        self.archive_name = folder.name
        self.tar = folder/"robot.tar"
        self.lens = json.loads(LENS.read_bytes())
        self.lens["fixed_height_m"] = .0862
        fit = json.loads((analysis/"rgb-wall-calibration-comparison-20261126.json").read_bytes())
        self.rgb_shift = float(fit["options"]["radial_shift"][0])
        self.lens["model"] = "mei-warp"
        self.lens["parameters"] = [*self.lens["parameters"], self.rgb_shift, 1., 0.]
        self.rgb_alignment = None
        if rgb_projection == "aligned":
            report = json.loads((analysis/"rgb-height-alignment-analysis-20261126.json").read_bytes())
            self.rgb_alignment = report["models"]["constant_plus_image_translation"]["params"]
            for index, key in ((0, "x"), (1, "y"), (8, "constant")):
                self.lens["parameters"][index] += self.rgb_alignment[key]
            cap = json.loads((analysis/"rgb-cap-support-20261126.json").read_bytes())
            self.lens["image_support"]["inner_cap"] = {key: cap[key] for key in (
                "centre_px", "radii_px", "margin_px", "step_deg", "first_angle_deg")}
        self.depth_lag_s = depth_lag_ms/1000
        # The archived native header is the first beam. Keep the legacy
        # offset available for reproducing the old optical replay.
        self.lidar_offset_ms = ((0. if pose_source == "internal" else 34.)
                                if lidar_offset_ms is None else lidar_offset_ms)
        self.floors = json.loads(calibration.read_bytes())["floors"]
        if search_all_slots:
            self.field_size, self.island = 3., (1., 1., 2., 2.)
            self.targets = {name: point+1.5 for section in ("bottom", "left", "top", "right")
                            for name, point in slots(section)}
            for gate, x in zip((0, 50, 100), (1., 1.5, 2.)):
                self.targets[f"bottom_40_{gate}"] = np.array([x, .40])
            self.template_slots = np.array(list(self.targets.values()))
        else:
            course = json.loads((analysis/"station-line-geometry.json").read_bytes())
            self.course = course["layout"]
            self.field_size, self.island = course["field_size"], course["inner_island"]
            self.drive = json.loads((analysis/"course-040-inner-drive.json").read_bytes())["completion"]
            inner_f = self.archive_name.endswith("-d08a8f")
            self.holds = self.drive["demo_observations"] if inner_f else []
            self.parked = self.drive["parking"]["state_t"] if inner_f else None
            self.targets = {sign: np.asarray(values[:2]) for sign, values in self.course.items()}
            self.targets["Empty control"] = np.round(dict(slots("right"))["right_40_100"]+1.5, 3)
            self.template_slots = np.array([point+1.5 for section in ("bottom", "left", "top", "right")
                                            for _, point in slots(section)])
        self.internal_pose = None
        if pose_source == "internal":
            self.optical = self.onboard = trajectory([])
        else:
            offset, _ = clock_offset(json.loads((folder/"clock-exchanges.json").read_bytes()))
            self.optical = read_pose(folder, offset, .125)
            witness_path = folder/"onboard-witness.jsonl"
            witness = [json.loads(line)["pose"] for line in witness_path.read_bytes().splitlines()] if witness_path.is_file() else []
            self.onboard = trajectory([(p["source_s"], p["x_m"], p["y_m"], math.radians(p["heading_deg"]))
                                       for p in witness])
        with tarfile.open(self.tar) as archive:
            members = {m.name.removeprefix("./"): m for m in archive if m.isfile()}
            self.captured_camera = self.captured_lidar = None
            self.captured_start = None
            if "shadow/inputs.bin" in members:
                with archive.extractfile(members["shadow/perception-summary.json"]) as stream:
                    summary = json.load(stream)
                capture = summary.get("input_capture", {})
                if capture.get("error") or capture.get("dropped") != 0:
                    raise ValueError("The detector input archive is incomplete")
                with archive.extractfile(members["trial-calibration.json"]) as stream:
                    calibrated = json.load(stream)
                self.lens, self.rgb_alignment, self.floors = (calibrated[key] for key in ("lens", "rgb_alignment", "floors"))
                self.captured_start = summary["start_monotonic_s"]
                (self.camera, self.sweeps, self.depth, self.captured_camera, self.captured_lidar) = captured_inputs(archive, members)
                if "completion.json" in members and not search_all_slots:
                    with archive.extractfile(members["completion.json"]) as stream:
                        completion = json.load(stream)
                    self.holds = completion.get("demo_observations", [])
                    self.parked = completion.get("parking", {}).get("state_t")
            else:
                self.camera = camera_index(archive, members)
                self.sweeps = sweep_index(archive, members, self.lidar_offset_ms/1000)
                self.depth = {}
                for side in self.floors:
                    ends, rows, payload = read_depth(archive, members, side)
                    with payload:
                        self.depth[side] = ends, rows, payload.read()
            if pose_source == "internal":
                if TRACE_NAME in members:
                    self.internal_pose = localization_trajectory(archive, members[TRACE_NAME])
                    self.internal_pose_label = "Onboard localization pose"
                else:
                    self.internal_pose = steering_trajectory(archive, members, causal=True)
                    self.internal_pose_label = "Onboard steering pose"
            else:
                self.steering = steering_trajectory(archive, members)
        if not self.camera or not self.sweeps:
            raise ValueError("The archive is missing an RGB or LiDAR stream")
        self.floor_history = {}
        if floor_history is not None:
            self.load_floor_history(floor_history)
        self.times = {"rgb": [record.stamp for record in self.camera], "lidar": [record[0] for record in self.sweeps]}
        self.available = {}
        for kind, values in (("rgb", [row.available for row in self.camera]),
                             ("lidar", [row[2]["received_t"] for row in self.sweeps])):
            ordered = sorted((stamp, index) for index, stamp in enumerate(values))
            self.available[kind] = [stamp for stamp, _ in ordered], [index for _, index in ordered]
        self.start = self.captured_start if self.captured_start is not None else min(stamps[0] for stamps in self.times.values())
        if search_all_slots:
            return
        text = (analysis/"perception-inspector"/"d08a8f.js").read_text(encoding="utf-8")
        summary = json.loads(text.split(" = ", 1)[1].rstrip(";\r\n"))
        for case in summary["cases"].values():
            case["frames"] = []
            if not inner_f:
                case.update(hold=None, close_hold=None, matched=None)
        self.approaches = []
        previous = analysis/"approach-fusion-90cm-20261126.json"
        benchmark = analysis/"approach-edge-geometry-90cm-20261126.json"
        deadlines = analysis/"sign-90cm-per-lap-20261126.json"
        prior = {}
        if self.internal_pose is None and benchmark.is_file() and previous.is_file():
            prior = {(row["lap"], row["target"]): row["candidate"] for row in json.loads(previous.read_bytes())["approaches"]
                     if row["run"] == self.archive_name}
        else:
            benchmark = previous
        if self.internal_pose is None and benchmark.is_file() and deadlines.is_file():
            results = {(row["lap"], row["target"]): row for row in json.loads(benchmark.read_bytes())["approaches"]
                       if row["run"] == self.archive_name}
            recorded = json.loads(deadlines.read_bytes())["runs"].get(self.archive_name, {})
            for row in recorded.get("opportunities", []):
                result = results.get((row["lap"], row["target"]))
                if row["complete_lap"] and result and row["target"] in self.targets:
                    self.approaches.append(dict(target=row["target"], lap=row["lap"], deadline_s=row["deadline_s"],
                                                rgb_visible=row["rgb_visible"], depth_visible=row["depth_visible"],
                                                baseline=result["baseline"], fusion=result["candidate"],
                                                prior=prior.get((row["lap"], row["target"]))))
        self.browser_summary = ("window.PERCEPTION_RUNS.d08a8f = " + json.dumps(summary, separators=(",", ":")) + ";").encode()
        self.browser_lens = ("window.PERCEPTION_SETUP.lens = " + json.dumps(self.lens, separators=(",", ":")) + ";").encode()
        if self.captured_start is not None and (folder/"live-score.json").is_file():
            report = json.loads((folder/"live-score.json").read_bytes())
            self.approaches = [dict(target=row["target"], lap=row["lap"], deadline_s=row["deadline_s"],
                                    rgb_visible=row["rgb_visible"], depth_visible=row["depth_visible"],
                                    baseline=None, fusion=row["result"])
                               for row in report["approaches"] if row["target"] in self.targets and row["complete_lap"]]

    def load_approach_report(self, path, deadlines):
        report = json.loads(path.read_bytes())
        source = "internal" if self.internal_pose is not None else "reference"
        if (report["run"] != self.archive_name or report["pose_source"] != source
                or not math.isclose(report["depth_lag_ms"], self.depth_lag_s*1000)
                or report["lidar_offset_ms"] != self.lidar_offset_ms):
            raise ValueError("The approach report uses a different recording or pose configuration")
        windows = json.loads(deadlines.read_bytes())["runs"][self.archive_name]["opportunities"]
        by_key = {(row["target"], row["lap"]): row for row in windows}
        self.approaches = []
        for row in report["approaches"]:
            key = row["target"], row["lap"]
            if row["target"] in self.targets:
                witness = by_key[key]
                self.approaches.append(dict(target=key[0], lap=key[1], deadline_s=row["deadline_s"],
                                            rgb_visible=witness["rgb_visible"], depth_visible=witness["depth_visible"],
                                            baseline=row["base"], fusion=row["result"]))

    def pose(self, stamp, available_s=None):
        if self.internal_pose is not None:
            available = stamp if available_s is None else available_s
            pose = self.internal_pose.at(stamp, available)
            return (pose, self.internal_pose_label) if pose is not None else (None, None)
        for poses, label in ((self.optical, "Optical Motion Tracking"), (self.onboard, "Recorded onboard witness")):
            if (pose := pose_at(poses, stamp)) is not None:
                return pose, label
        return None, None

    def rgb_pose(self, stamp, available_s=None):
        pose, label = self.pose(stamp, available_s)
        if pose is not None or self.internal_pose is not None:
            return pose, label
        i = np.searchsorted(self.optical[:, 0], stamp)
        if i == 0 or i == len(self.optical):
            return None, None
        before, after = self.optical[i-1:i+1]
        if after[0]-before[0] > .8:
            return None, None
        # Fill short gaps only when the steering trace agrees with the optical
        # witness on both sides. This is retrospective RGB registration.
        for check in (before, after):
            nearby = pose_at(self.steering, check[0])
            if nearby is None or (np.linalg.norm(nearby[0]-check[1:3]) > .050
                                  or abs(math.remainder(nearby[1]-check[3], math.tau)) > math.radians(5)):
                return None, None
        if (fallback := pose_at(self.steering, stamp)) is not None:
            return fallback, "Recorded steering pose · checked before and after against Optical Motion Tracking"
        return None, None

    def rgb_geometry(self, index, goal):
        if index is None:
            return None, None, None, None
        record = self.camera[index]
        pose, source = self.rgb_pose(record.stamp, record.available)
        if pose is None:
            return None, source, None, None
        xy, heading = pose
        local = (goal-xy) @ rotation(-heading) - [.0975+self.lens["parameters"][7], 0.]
        distance = float(np.linalg.norm(local))
        guides = rgb_height_guides(self.lens, local, -heading) if distance >= .10 else None
        return pose, source, local, guides

    @lru_cache(maxsize=2)
    def camera_payload(self, index):
        pointing = self.camera[index]
        with self.tar.open("rb") as stream:
            stream.seek(pointing.offset)
            if self.captured_camera is not None:
                meta, size = self.captured_camera[pointing.offset]
                return meta, stream.read(size)
            record, payload = next(read_records(stream))
        meta = record["metadata"]
        return {**meta, "colour_space": meta["color_space"]}, payload

    @lru_cache(maxsize=24)
    def image(self, index):
        meta, payload = self.camera_payload(index)
        if self.captured_camera is not None:
            from live_perception_shadow import convert_rgb

            return convert_rgb(meta, payload), meta.get("exposure_us")
        return rgb_from_record(meta, payload), meta["control_metadata"].get("ExposureTime")

    @lru_cache(maxsize=24)
    def jpeg(self, index):
        image, _ = self.image(index)
        ok, buf = cv2.imencode(".jpg", cv2.cvtColor(image, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 92])
        if not ok:
            raise ValueError("Could not encode the RGB frame")
        return buf.tobytes()

    def matched_index(self, sensor, stamp):
        stamps = self.times[sensor]
        index = nearest(stamps, stamp)
        return index if abs(stamps[index]-stamp) <= .15 else None

    @lru_cache(maxsize=96)
    def registered_sweep(self, index):
        midpoint, start, row, stamped = self.sweeps[index]
        if self.captured_lidar is not None:
            entry = self.captured_lidar.get(row["received_t"])
            if entry is None:
                return None, None
            meta, payload = entry
            return (registered_rays(meta, payload), meta["midpoint"], meta["scan_receipt"]), "Accepted LiDAR fit"
        if stamped:
            if self.internal_pose is not None:
                ranges = np.asarray(row["ranges"])
                usable = np.flatnonzero(np.isfinite(ranges) & (ranges >= row["range_min"]) & (ranges <= row["range_max"]))
                if len(usable):
                    received = float(row["received_t"])
                    poses = self.internal_pose.at_many(start+usable*row["time_increment"], received)
                    good = np.isfinite(poses[:, 0])
                    if good.all():
                        heading = poses[:, 2]
                        origins = poses[:, :2]+.0975*np.column_stack((np.cos(heading), np.sin(heading)))
                        angle = heading+row["angle_min"]+usable*row["angle_increment"]
                        rays = np.column_stack((np.cos(angle), np.sin(angle)))
                        return ((origins, rays, ranges[usable]), midpoint, received), self.internal_pose_label
                return None, None
            end = start+len(row["ranges"])*row["time_increment"]
            for poses, name in ((self.optical, "Optical Motion Tracking"), (self.onboard, "Recorded onboard witness")):
                if largest_gap(poses, start, end) > .35:
                    continue
                sample = rays_at(([midpoint], [(midpoint, start, row)]), poses, midpoint)
                if sample is not None:
                    return sample, name
        return None, None

    def laser(self, index, goal):
        sample, name = self.registered_sweep(index)
        if sample is None:
            return raw_sweep(self.sweeps[index][2])
        return dict(trace_lidar(sample, goal, self.course), reference=name)

    @lru_cache(maxsize=384)
    def lidar_slot(self, index, target):
        sample, _ = self.registered_sweep(index)
        if sample is None:
            return None
        (origins, rays, ranges), _, _ = sample
        return lidar_roi(origins+rays*ranges[:, None], self.targets[target])

    def depth_sample(self, side, anchor):
        times, rows, data = self.depth[side]
        return depth_at((times, rows, io.BytesIO(data)), anchor)

    def depth_pose(self, side, index):
        received = self.depth[side][0][index]
        return self.pose(received-self.depth_lag_s, received)

    def depth_codes(self, side, index):
        times = self.depth[side][0]
        return self.depth_sample(side, times[index])[0]

    @lru_cache(maxsize=144)
    def depth_floor_sample(self, side, index, *, fast=False, native=False):
        data = self.depth_codes(side, index)
        turn, nominal = self.floors[side]
        trace = {}
        floor = dynamic_floor(data, turn, nominal, trace=trace, fast=fast, native=native)
        return np.rot90(data[0], turn), floor, trace["floor_samples"]

    def load_floor_history(self, path):
        document = json.loads(path.read_bytes())
        for side, (times, _, _) in self.depth.items():
            record = document[side]
            if (not times or len(times) != record["packets"] or times[0] != record["first_received_s"]
                    or times[-1] != record["last_received_s"]):
                raise ValueError(f"{side} floor history does not match the recording")
            entries = record["issued"]
            indices = [entry["index"] for entry in entries]
            if not indices or indices[0] != 0 or indices != sorted(set(indices)) or indices[-1] >= len(times):
                raise ValueError(f"{side} floor history has invalid packet indices")
            for entry in entries:
                for model in FLOOR_MODELS.keys()-{"packet"}:
                    values = entry[model]
                    if len(values) != 2 or not all(math.isfinite(value) for value in values):
                        raise ValueError(f"{side} floor history has invalid plane coefficients")
            self.floor_history[side] = indices, entries

    def cluster_floor(self, side, index, model="packet", *, fast=False, native=False):
        codes, floor, current_floor = self.depth_floor_sample(side, index, fast=fast, native=native)
        if model != "packet" and side in self.floor_history:
            indices, entries = self.floor_history[side]
            entry = entries[bisect_right(indices, index)-1]
            if entry["history"] >= 3:
                return codes, entry[model], model
        if floor is not None:
            return codes, floor["coefficients"], "current"
        times = self.depth[side][0]
        nominal = self.floors[side][1]["coefficients"]
        # A short fit gap need not reset the guides to bench calibration.
        # After 250 ms, require broad current support and compare both planes.
        if current_floor.sum() >= 30:
            measured = decode(codes, axial=True)[current_floor]
            horizontal = U[current_floor]
            elevation = V[current_floor]
            left = horizontal < 0
            broad_support = (left.sum() >= 40 and (~left).sum() >= 40
                             and np.ptp(horizontal) >= .60 and np.ptp(measured) >= .10)
            if broad_support:
                bench_residual = abs(LENS_HEIGHT + measured*(elevation-nominal[0]-nominal[1]*horizontal))
                bench_inliers = np.count_nonzero(bench_residual <= .006)
            for previous in range(index-1, -1, -1):
                age = times[index]-times[previous]
                extended = age > .25 or index-previous > 5
                if age > .45 or (extended and not broad_support):
                    break
                _, prior, _ = self.depth_floor_sample(side, previous, fast=fast, native=native)
                if prior is not None:
                    pitch, roll = prior["coefficients"]
                    residual = abs(LENS_HEIGHT + measured*(elevation-pitch-roll*horizontal))
                    if extended:
                        inliers = np.count_nonzero(residual <= .006)
                        if (inliers < max(bench_inliers, .85*len(measured)) or
                                max(np.median(residual[left]), np.median(residual[~left])) > .0045):
                            continue
                    elif np.median(residual) > .006:
                        continue
                    return codes, prior["coefficients"], "recent fit, checked"
        return codes, nominal, "calibrated"

    @lru_cache(maxsize=640)
    def depth_cluster(self, side, index, target, floor_model="packet"):
        pose, reference = self.depth_pose(side, index)
        if pose is None:
            return None
        goal = self.targets[target]
        forward, lateral, _, _ = depth_projection(pose, goal, side)
        if forward <= 0 or forward > 2.1 or abs(lateral) > .70*forward+.10:
            return None
        codes, floor, source = self.cluster_floor(side, index, floor_model)
        trace = {}
        area, axial, above = depth_neighbourhood(codes, pose, goal, side, floor, trace)
        cluster = slot_cluster(codes, axial, above, area, trace)
        return dict(cluster, floor_reference=source, pose_reference=reference)

    # A four-second rolling window can revisit more than 384 RGB/slot pairs.
    @lru_cache(maxsize=4096)
    def floor_rgb(self, index, target):
        return self.floor_rgb_sample(index,target)

    def floor_rgb_sample(self, index, target, *, sampler=None, quick_reject=False, pose=None):
        record = self.camera[index]
        if pose is None:
            pose, _ = self.rgb_pose(record.stamp, record.available)
        if pose is None:
            return {}
        goal = self.targets[target]
        xy, heading = pose
        local = (goal-xy)@rotation(-heading)-[.0975+self.lens["parameters"][7], 0.]
        if not .18 <= np.linalg.norm(local) <= 2.15:
            return {}
        image = self.image(index)[0] if sampler is None else None
        return floor_contrast(image, self.lens, pose, goal, self.field_size, self.island,
                              local_white=self.rgb_alignment is not None, maximum_range_m=2.15,
                              sampler=sampler, quick_reject=quick_reject)

    @lru_cache(maxsize=2)
    def rgb_grid(self, index):
        return NativeRGBGrid(*self.camera_payload(index))

    def recent(self, kind, deadline, duration):
        times, indices = self.available[kind]
        start = bisect_right(times, deadline-duration)
        end = bisect_right(times, deadline)
        return zip(times[start:end], indices[start:end])

    def early_evidence(self, target, deadline, *, since=None, colour_candidates=True, floor_model="packet"):
        horizon = deadline-since if since is not None else math.inf
        lidar = [(time, row) for time, i in self.recent("lidar", deadline, min(horizon, LIDAR_HISTORY_S))
                 if (row := self.lidar_slot(i, target)) is not None]
        supports = [time for time, row in lidar if row["supported"]]
        lidar_present = len(supports) >= 2 and deadline-supports[-1] <= .23
        depth = []
        for side in self.depth:
            times = self.depth[side][0]
            for i in range(bisect_right(times, deadline-min(horizon, DEPTH_HISTORY_S)), bisect_right(times, deadline)):
                if (cluster := self.depth_cluster(side, i, target, floor_model)) is not None:
                    depth.append((times[i], cluster))
        height = presence_and_height(sorted(depth, key=lambda item: item[0]), lidar_present, deadline)
        present = lidar_present or height["depth_presence"]
        colour = (colour_confirmation([(time, self.floor_rgb(i, target)) for time, i in
                                       self.recent("rgb", deadline, min(horizon, RGB_HISTORY_S))],
                                      present, deadline) if present or colour_candidates else dict(colour=None))
        return dict(height, **colour, lidar_presence=lidar_present, lidar_support=len(supports),
                    lidar_hits=lidar[-1][1]["hits"] if lidar else None, cutoff_s=deadline)

    @lru_cache(maxsize=80)
    def sample(self, primary, index, target, floor_model="packet"):
        stamp = self.times[primary][index]
        rgb = index if primary == "rgb" else self.matched_index("rgb", stamp)
        lidar = index if primary == "lidar" else self.matched_index("lidar", stamp)
        anchor, name = self.pose(stamp)
        goal = self.targets[target]
        rgb_pose, rgb_name, local, guides = self.rgb_geometry(rgb, goal)
        visibility = None
        if guides is not None:
            edge, cap = rgb_sample_visibility(np.asarray(guides), self.lens["image_support"])
            visibility = dict(edge=edge.sum(axis=1).tolist(), cap=cap.sum(axis=1).tolist(), total=edge.shape[1])
        view = None
        exposure = None
        distance = None
        if rgb is not None:
            image, exposure = self.image(rgb)
        if local is not None:
            distance = float(np.linalg.norm(local))
            if .18 <= distance <= 2.15:
                view = trace_rgb(image, self.lens, rgb_pose, goal, None, check_short=True)
                floor_trace = {}
                measured_floor = floor_contrast(image, self.lens, rgb_pose, goal, self.field_size, self.island,
                                                trace=floor_trace, local_white=self.rgb_alignment is not None, maximum_range_m=2.15)
                view["floor_contrast"] = dict(measured_floor, trace=floor_trace)
        depth = {}
        for side in self.depth:
            selected = self.depth_sample(side, stamp)
            if selected is None:
                depth[side] = None
                continue
            received = stamp+selected[1]
            capture = received-self.depth_lag_s
            depth_pose, depth_name = self.pose(capture, received)
            receipt_pose = self.pose(received)[0]
            earlier_pose = rgb_pose or anchor
            old_column = depth_column(earlier_pose, goal, side) if earlier_pose is not None else None
            receipt_column = depth_column(receipt_pose, goal, side) if receipt_pose is not None else None
            new_column = depth_column(depth_pose, goal, side) if depth_pose is not None else None
            timed_sample = (selected[0], capture-stamp)
            depth_index = nearest(self.depth[side][0], received)
            cluster_floor = self.cluster_floor(side, depth_index, floor_model)[1:] if depth_pose is not None else None
            depth[side] = dict(trace_depth(timed_sample, depth_pose, goal, side, self.floors[side], include_area=True,
                                           include_cluster=True, cluster_floor=cluster_floor,
                                           template_island=self.island, template_slots=self.template_slots),
                               pose_reference=depth_name, received_s=received, estimated_capture_s=capture,
                               receipt_offset_ms=round((received-stamp)*1000, 2),
                               paired_to="RGB" if primary == "rgb" else "LiDAR",
                               rgb_time_column=old_column, receipt_time_column=receipt_column, capture_time_column=new_column)
        laser = self.laser(lidar, goal) if lidar is not None else None
        # Use the paired sweep pose on the field map and the exact RGB pose for its own overlays.
        lidar_pose = self.pose(self.times["lidar"][lidar], self.sweeps[lidar][2]["received_t"])[0] if lidar is not None else None
        map_pose = lidar_pose or anchor
        mode = ("Parked" if self.parked is not None and stamp >= self.parked else "Observation hold" if any(
            hold["rest_t"] <= stamp <= hold["release_t"] for hold in self.holds) else "Recorded run")
        cutoff = self.camera[rgb].available if primary == "rgb" else self.sweeps[index][2]["received_t"]
        return dict(t=stamp, primary=primary, index=index, target=target, mode=mode,
                    early=self.early_evidence(target, cutoff, floor_model=floor_model),
                    photo=f"/image/{rgb}.jpg" if rgb is not None else None,
                    rgb_index=rgb, lidar_index=lidar,
                    rgb_dt=None if rgb is None else self.times["rgb"][rgb]-stamp,
                    lidar_dt=None if lidar is None else self.times["lidar"][lidar]-stamp,
                    location_source=name, rgb_location_source=rgb_name, depth=depth, lidar=laser, rgb=view,
                    rgb_height_guides=guides, rgb_visibility=visibility, rgb_pose=rgb_pose[0].tolist() if rgb_pose is not None else None,
                    rgb_heading=math.degrees(rgb_pose[1]) if rgb_pose is not None else None,
                    pose=map_pose[0].tolist() if map_pose is not None else None,
                    heading=math.degrees(map_pose[1]) if map_pose is not None else None,
                    exposure=exposure, range_m=distance, height_votes={side: None if item is None else item["result"].get("height_class")
                                                                     for side, item in depth.items()})


class HeightGuideMarks:
    def __init__(self, path, recording):
        self.path = path
        self.recording = recording
        self.lock = Lock()

    def _read(self):
        try:
            document = json.loads(self.path.read_bytes())
        except FileNotFoundError:
            return dict(version=1, recording=self.recording.archive_name, marks=[])
        if (not isinstance(document, dict) or document.get("recording") != self.recording.archive_name
                or document.get("version") != 1 or not isinstance(document.get("marks"), list)):
            raise ValueError("The alignment file belongs to a different recording or format")
        return document

    def read(self):
        with self.lock:
            return self._read()

    def save(self, data):
        run = self.recording
        if not isinstance(data, dict):
            raise ValueError("Expected an RGB height alignment")
        index, target, height, shift = (data.get(key) for key in ("rgb_index", "target", "height_mm", "shift_px"))
        if (type(index) is not int or not 0 <= index < len(run.camera)
                or not isinstance(target, str) or target not in run.course
                or type(height) is not int or height not in (0, 50, 100, 150)
                or type(shift) not in (int, float) or not -24 <= shift <= 24):
            raise ValueError("Invalid RGB frame, target, reference height, or shift")
        expected_height = run.course[target][2]
        if height not in (0, expected_height):
            raise ValueError("Select the floor or the known top height of this sign")
        goal = run.targets[target]
        pose, source, local, guides = run.rgb_geometry(index, goal)
        if guides is None:
            raise ValueError("This frame has no registered RGB height guide")
        reference = guides[height//50]
        centre = run.lens["parameters"][:2]
        dx, dy = np.subtract(reference[len(reference)//2], centre)
        row = dict(rgb_index=index, rgb_frame=index+1, sequence=run.camera[index].sequence,
                   source_s=run.camera[index].stamp, elapsed_s=run.camera[index].stamp-run.start,
                   target=target, target_m=goal.tolist(), height_mm=height, shift_px=round(float(shift), 2),
                   range_m=float(np.linalg.norm(local)), bearing_deg=math.degrees(math.atan2(local[1], local[0])),
                   image_angle_deg=math.degrees(math.atan2(dy, dx)), reference_curve_px=reference,
                   lens=run.lens, pose_source=source, rear_axle_m=pose[0].tolist(),
                   heading_deg=math.degrees(pose[1]), saved_utc=datetime.now(timezone.utc).isoformat())
        with self.lock:
            document = self._read()
            key = (index, target, height)
            marks = [old for old in document["marks"] if (old["rgb_index"], old["target"], old["height_mm"]) != key]
            document["marks"] = [*marks, row]
            temporary = self.path.with_name(self.path.name+".tmp")
            temporary.write_text(json.dumps(document, indent=2, allow_nan=False)+"\n", encoding="utf-8")
            temporary.replace(self.path)
        return row


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, recording, height_marks, directory, floor_default="packet", **kwargs):
        self.recording = recording
        self.height_marks = height_marks
        self.floor_default = floor_default
        super().__init__(*args, directory=directory, **kwargs)

    def send_data(self, payload, kind, *, encoding=None):
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(payload)))
        if encoding:
            self.send_header("Content-Encoding", encoding)
            self.send_header("Vary", "Accept-Encoding")
        self.end_headers()
        try:
            self.wfile.write(payload)
        except (ConnectionResetError, ConnectionAbortedError, BrokenPipeError):
            pass  # A later scrub request superseded this one.

    def send_json(self, payload):
        data = json.dumps(payload, separators=(",", ":"), allow_nan=False).encode()
        if "gzip" in self.headers.get("Accept-Encoding", ""):
            self.send_data(gzip.compress(data, compresslevel=3), "application/json", encoding="gzip")
        else:
            self.send_data(data, "application/json")

    def do_GET(self):
        url = urlsplit(self.path)
        run = self.recording
        try:
            if url.path in {"/", "/full-run"}:
                document = Path(self.directory, "index.html").read_text(encoding="utf-8")
                document = re.sub(r'^  <script defer src="(?:4a9c35|ac7046)\.js"></script>\s*$', "", document,
                                  flags=re.MULTILINE)
                document = document.replace('src="d08a8f.js"', 'src="full_run_targets.js"')
                document = document.replace('<script defer src="setup.js"></script>',
                                            '<script defer src="setup.js"></script>\n  <script defer src="full_run_lens.js"></script>')
                document = document.replace('<script defer src="calibration.js"></script>',
                                            '<script defer src="calibration.js"></script>\n  <script defer src="full_run.js"></script>')
                document = document.replace('<script defer src="viewer.js"></script>',
                    '<script>window.PERCEPTION_FULL = true;</script>\n  <script defer src="viewer.js"></script>')
                self.send_data(document.encode(), "text/html; charset=utf-8")
                return
            if url.path == "/full_run_targets.js":
                self.send_data(run.browser_summary, "text/javascript; charset=utf-8")
                return
            if url.path == "/full_run_lens.js":
                self.send_data(run.browser_lens, "text/javascript; charset=utf-8")
                return
            if url.path == "/api/index":
                self.send_json(dict(origin=run.start, parked=run.parked, times=run.times, rgb_shift_px=run.rgb_shift,
                                    rgb_alignment=run.rgb_alignment, depth_lag_ms=run.depth_lag_s*1000,
                                    recording=run.archive_name, approaches=run.approaches,
                                    captured_detector_inputs=run.captured_start is not None,
                                    pose_source="internal" if run.internal_pose is not None else "reference",
                                    pose_label=getattr(run, "internal_pose_label", None),
                                    floor_models=FLOOR_MODELS if run.floor_history else {"packet": FLOOR_MODELS["packet"]},
                                    floor_default=self.floor_default))
                return
            if url.path == "/api/rgb-height-marks":
                self.send_json(self.height_marks.read())
                return
            if url.path == "/api/sample":
                values = parse_qs(url.query)
                sensor = values.get("sensor", [""])[0]
                target = values.get("target", [""])[0]
                index = int(values.get("index", ["-1"])[0])
                floor_model = values.get("floor", [self.floor_default])[0]
                if (sensor not in run.times or target not in run.targets or not 0 <= index < len(run.times[sensor])
                        or floor_model not in FLOOR_MODELS or (floor_model != "packet" and not run.floor_history)):
                    self.send_error(400, "Unknown sensor, sample, target, or floor model")
                    return
                self.send_json(run.sample(sensor, index, target, floor_model))
                return
            if match := re.fullmatch(r"/image/(\d+)\.jpg", url.path):
                index = int(match[1])
                if not 0 <= index < len(run.camera):
                    self.send_error(404, "Unknown RGB frame")
                    return
                self.send_data(run.jpeg(index), "image/jpeg")
                return
        except ValueError as error:
            self.send_error(400, str(error))
            return
        super().do_GET()

    def do_POST(self):
        if self.path != "/api/rgb-height-marks":
            self.send_error(404)
            return
        port = self.server.server_address[1]
        if self.headers.get("Origin") not in (f"http://127.0.0.1:{port}", f"http://localhost:{port}"):
            self.send_error(403)
            return
        if self.headers.get_content_type() != "application/json":
            self.send_error(415)
            return
        try:
            length = int(self.headers.get("Content-Length", 0))
            if not 0 < length <= 1024:
                raise ValueError("Invalid alignment size")
            self.send_json(self.height_marks.save(json.loads(self.rfile.read(length))))
        except ValueError as error:
            self.send_error(400, str(error))
        except OSError:
            self.send_error(500, "Could not save the alignment file")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, required=True)
    parser.add_argument("--analysis", type=Path, required=True)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--port", type=int, default=8871)
    parser.add_argument("--depth-lag-ms", type=float, default=60., help="Replay estimate from depth exposure to USB receipt")
    parser.add_argument("--rgb-projection", choices=("aligned", "wall"), default="aligned")
    parser.add_argument("--pose-source", choices=("reference", "internal"), default="reference")
    parser.add_argument("--approach-report", type=Path, help="Show saved approach scores for this replay")
    parser.add_argument("--height-guide-marks", type=Path, help="Destination for saved RGB alignment samples")
    parser.add_argument("--floor-history", type=Path, help="Causal floor estimates prepared from this recording")
    parser.add_argument("--floor-default", choices=FLOOR_MODELS, default="packet")
    args = parser.parse_args()
    if not math.isfinite(args.depth_lag_ms) or not 0 <= args.depth_lag_ms <= 1000:
        parser.error("Depth lag must be between 0 and 1000 ms")
    if args.floor_default != "packet" and args.floor_history is None:
        parser.error("The selected default requires a floor history")
    cv2.setNumThreads(1)
    recording = Recording(args.archive, args.analysis, args.calibration, depth_lag_ms=args.depth_lag_ms,
                          rgb_projection=args.rgb_projection, floor_history=args.floor_history, pose_source=args.pose_source)
    if args.approach_report is not None:
        recording.load_approach_report(args.approach_report, args.analysis/"sign-90cm-per-lap-20261126.json")
    marks = HeightGuideMarks(args.height_guide_marks or args.analysis/"rgb-height-guide-marks.json", recording)
    serve = partial(Handler, recording=recording, height_marks=marks, directory=str(args.analysis/"perception-inspector"),
                    floor_default=args.floor_default)
    with ThreadingHTTPServer(("127.0.0.1", args.port), serve) as server:
        print(f"http://127.0.0.1:{args.port}/full-run · {len(recording.camera)} RGB frames · {len(recording.sweeps)} LiDAR sweeps",
              flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
