"""Build a read-only replay from a byte-verified, trusted competition archive."""

import argparse
import base64
import csv
import io
import itertools
import json
import math
import re
import shutil
import statistics
import sys
import tarfile
from pathlib import Path

import numpy as np
from PIL import Image

TOOLS = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(TOOLS / "measurement"), str(TOOLS / "depth_bench")]
from sen0581 import Parser
from session import read_records

PREFIX = "1-clean/"
SECTION_TITLES = {"bottom": "Bay exit", "left": "Corner 1", "top": "Corner 2", "right": "Corner 3"}


def read_json(archive, name, default=None):
    try:
        with archive.extractfile(PREFIX + name) as source:
            return json.load(source)
    except KeyError:
        return default


def read_rows(archive, name):
    with io.TextIOWrapper(archive.extractfile(PREFIX + name), encoding="utf-8") as source:
        return list(csv.DictReader(source))


def number(value):
    result = float(value) if value not in ("", None) else None
    return result if result is not None and math.isfinite(result) else None


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n",
                    encoding="utf-8")


def hold_windows(debug, commands):
    sections = list(dict.fromkeys(row["demo_observation_section"] for row in debug
                                  if row["demo_observation_phase"] == "observe"))
    groups = [list(group) for reason, group in itertools.groupby(
        range(len(commands)), key=lambda index: commands[index]["reason"])
        if reason == "demo_observation_hold"]
    if len(groups) != len(sections):
        raise ValueError(f"Cannot match {len(groups)} command holds to {len(sections)} observed sections")

    holds = []
    for section, indices in zip(sections, groups):
        brake = float(commands[indices[0]]["t"])
        last = indices[-1]
        release = float(commands[last + 1]["t"]) if last + 1 < len(commands) else None
        end = (release if release is not None else float(commands[last]["t"])) + .55
        observe_rows = [float(row["t"]) for row in debug if
                        row["demo_observation_section"] == section and row["demo_observation_phase"] == "observe"]
        if not any(brake <= stamp <= end for stamp in observe_rows):
            raise ValueError(f"Observation state does not overlap the {section} brake window")
        holds.append(dict(section=section, title=SECTION_TITLES[section], brake=brake, release=release,
                          observe=observe_rows[0], start=brake - .65, end=end,
                          camera=[], depth=[], lidar=[], otos=[], drive=[]))
    if not holds:
        raise ValueError("No observation holds found")
    return holds


def containing(holds, stamp):
    return next((hold for hold in holds if hold["start"] <= stamp <= hold["end"]), None)


def relative(hold, stamp):
    return round((stamp - hold["brake"]) * 1000, 2)


def series_rows(commands, holds):
    fields = dict(target="target_mps", speed="motion_speed_feedback_mps",
                  steering="steering_applied_norm", duty="motion_applied_duty",
                  x="control_x_m", y="control_y_m", heading="control_heading_deg")
    for row in commands:
        stamp = float(row["t"])
        hold = containing(holds, stamp)
        if hold is not None:
            points = {key: number(row[field]) for key, field in fields.items()}
            hold["drive"].append(dict(t=relative(hold, stamp), mode=row["motion_applied_mode"],
                                      reason=row["reason"], **points))


def option(argv, name, default):
    return type(default)(argv[argv.index(name) + 1]) if name in argv else default


def acquisition(archive, holds, argv):
    mode = option(argv, "--lidar-timestamp-mode", "header")
    header_offset = option(argv, "--lidar-time-offset-s", .034)
    receive_latency = option(argv, "--lidar-latency-s", 0.)
    fields = [("x", .0975), ("y", 0.), ("h", 0.)]
    mount = {key: option(argv, f"--lidar-offset-{key}", default) for key, default in fields}
    for member in sorted(archive.getmembers(), key=lambda member: member.name):
        if not re.fullmatch(PREFIX + r"acquisition_\d+\.npz", member.name):
            continue
        with np.load(io.BytesIO(archive.extractfile(member).read()), allow_pickle=True) as chunk:
            for row in chunk["frames"]:
                stamp = row["received_t"]
                if row["stream"] == "otos":
                    hold = containing(holds, stamp)
                    if hold is not None:
                        x, y, heading = row["position_m_deg"]
                        vx, vy, yaw_rate = row["velocity_mps_dps"]
                        hold["otos"].append(dict(t=relative(hold, stamp), x=number(x), y=number(y), h=number(heading),
                                                 vx=number(vx), vy=number(vy), yaw=number(yaw_rate),
                                                 status=row.get("status"), admitted=row.get("admitted_to_control")))
                elif row["stream"] == "lidar_ros":
                    duration = row["scan_time"] or row["time_increment"] * (len(row["ranges"]) - 1)
                    if mode == "header" and row["header_stamp_ns"] > 0 and row["ros_now_s"] > 0:
                        mid = stamp + (row["header_stamp_ns"] * 1e-9 - row["ros_now_s"]) + header_offset + duration / 2
                    else:
                        mid = stamp - receive_latency + (duration / 2 if mode == "receive-start" else -duration / 2)
                    hold = containing(holds, mid)
                    if hold is not None:
                        ranges = np.asarray(row["ranges"])
                        valid = np.isfinite(ranges) & (ranges >= row["range_min"]) & (ranges <= row["range_max"])
                        angle = row["angle_min"] + np.flatnonzero(valid) * row["angle_increment"] + math.radians(mount["h"])
                        x = mount["x"] + ranges[valid] * np.cos(angle)
                        y = mount["y"] + ranges[valid] * np.sin(angle)
                        xy = np.clip(np.rint(np.column_stack((x, y)) * 1000), -32767, 32767).astype("<i2")
                        hold["lidar"].append(dict(t=relative(hold, mid), receipt=relative(hold, stamp),
                                                  points=base64.b64encode(xy.tobytes()).decode("ascii"),
                                                  count=len(xy)))
    return mount


def append_depth(hold, frame, stamp, estimated=False):
    hold["depth"].append(dict(t=relative(hold, stamp), id=frame.frame_id,
                              w=frame.width, h=frame.height, estimated=estimated,
                              pixels=base64.b64encode(frame.pixels).decode("ascii")))


def recover_depth_tail(frames, holds, indexed):
    """The depth payload and journal buffer separately. Mark every inferred time."""
    if not (frames and indexed):
        return
    rates = []
    for a, b in itertools.pairwise(indexed):
        step = (b["frame_id"] - a["frame_id"]) % 65536
        if a["section"] == b["section"] and 0 < step < 3:
            rates.append((b["received_s"] - a["received_s"]) / step)
    if not rates:
        return
    period = statistics.median(rates)
    if not .04 < period < .07:
        return
    groups = [[]]
    for frame in frames:
        if groups[-1] and (frame.frame_id - groups[-1][-1].frame_id) % 65536 > 8:
            groups.append([])
        groups[-1].append(frame)
    last = indexed[-1]
    anchor = next((index for index, hold in enumerate(holds) if hold["section"] == last["section"]), None)
    if anchor is None:
        return
    adjacent = (groups[0][0].frame_id - last["frame_id"]) % 65536 <= 3
    remaining = holds[anchor if adjacent else anchor + 1:]
    if len(groups) != len(remaining):
        return
    for group, hold in zip(groups, remaining):
        low = hold["brake"] - .5
        if hold["release"] is None:
            continue
        high = hold["release"] + .2
        first_id = group[0].frame_id
        steps = [(frame.frame_id - first_id) % 65536 for frame in group]
        duration = steps[-1] * period
        if duration > high - low + .06:
            continue
        if hold["section"] == last["section"]:
            origin = last["received_s"] + ((first_id - last["frame_id"]) % 65536) * period
        elif duration > .70 * (high - low):
            origin = (low + high - duration) / 2
        else:
            continue
        for frame, step in zip(group, steps):
            stamp = origin + step * period
            if hold["start"] <= stamp <= hold["end"]:
                append_depth(hold, frame, stamp, estimated=True)


def depth_frames(archive, holds, departure=None):
    summary = read_json(archive, "depth/depth-summary.json", {})
    try:
        index = archive.extractfile(PREFIX + "depth/frames.jsonl")
        packets = archive.extractfile(PREFIX + "depth/packets.bin")
    except KeyError:
        return None
    indexed = []
    end = 0
    with index, packets:
        for line in index:
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                if not line.endswith(b"\n"):
                    break
                raise
            packets.seek(row["offset"])
            data = packets.read(row["size"])
            if len(data) < row["size"]:
                break
            decoded = Parser().feed(data)
            if len(decoded) != 1 or decoded[0].frame_id != row["frame_id"]:
                raise ValueError(f"Invalid recorded depth packet at byte {row['offset']}")
            indexed.append(row)
            end = row["offset"] + row["size"]
            if departure is not None and row["section"] == "departure":
                append_depth(departure, decoded[0], row["received_s"])
            hold = containing(holds, row["received_s"])
            if hold is not None and (hold["section"] == row["section"] or
                                     (row["section"] == "departure" and
                                      hold["section"] == summary.get("departure_first_hold"))):
                append_depth(hold, decoded[0], row["received_s"])
        packets.seek(end)
        recover_depth_tail(Parser().feed(packets.read()), holds, indexed)
    return summary.get("unit_confirmed")


def camera_clock(archive):
    completion = read_json(archive, "onboard-camera/completion.json", {})
    quality = read_json(archive, "onboard-camera/capture-quality.json", {})
    for report in (quality, completion, completion.get("capture_quality", {})):
        delta = report.get("image_selection", {}).get("camera_clock_offset_ns")
        if delta is not None:
            return int(delta), "Exposure time mapped to the Pi clock"
    offsets = []
    for member in archive.getmembers():
        if not re.fullmatch(PREFIX + r"onboard-camera/clocks-\d+\.ctr", member.name):
            continue
        with archive.extractfile(member) as source:
            for _, payload in read_records(source, recover_tail=True):
                row = json.loads(payload)
                if row.get("boottime_ns") is not None:
                    offsets.append(row["boottime_ns"] -
                                   (row["monotonic_before_ns"] + row["monotonic_after_ns"]) // 2)
    if offsets:
        return int(statistics.median(offsets)), "Exposure time mapped to the Pi clock"
    return None, "Pi receipt time · exposure synchronization unavailable"


def camera_image(payload, meta):
    width, height, stride = (meta[key] for key in ("width", "height", "stride"))
    sizes = meta["plane_lengths"]
    if meta["pixel_format"] != "YUV420" or len(sizes) != 3 or sum(sizes) != len(payload):
        raise ValueError("Unexpected camera plane layout")
    pixels = np.frombuffer(payload, dtype=np.uint8)
    y, u, v = np.split(pixels, (sizes[0], sizes[0] + sizes[1]))
    y = y.reshape(-1, stride)[:height, :width]
    u = u.reshape(height // 2, -1)[:, :width // 2].repeat(2, axis=0).repeat(2, axis=1)
    v = v.reshape(height // 2, -1)[:, :width // 2].repeat(2, axis=0).repeat(2, axis=1)
    return Image.frombytes("YCbCr", (width, height), np.dstack((y, u, v)).tobytes())


def camera_frames(archive, holds, destination, clock_archive=None):
    offset, clock = camera_clock(archive)
    if offset is None and clock_archive is not None:
        with tarfile.open(clock_archive) as reference:
            manifests = [read_json(entry, "onboard-camera/manifest.json", {}) for entry in (archive, reference)]
            boot, reference_boot = [entry.get("context", {}).get("boot_id") for entry in manifests]
            if boot is None or boot != reference_boot:
                raise ValueError("The camera clock reference must be recorded during the same Pi boot")
            offset, _ = camera_clock(reference)
            if offset is None:
                raise ValueError("The reference recording has no measured camera clock offset")
            clock = "Exposure time · clock offset from the corrected rehearsal on the same Pi boot"
    members = sorted((member for member in archive.getmembers()
                      if re.fullmatch(PREFIX + r"onboard-camera/camera-\d+\.ctr", member.name)),
                     key=lambda member: member.name)
    for index, member in enumerate(members):
        with archive.extractfile(member) as source:
            for row, payload in read_records(source, recover_tail=index == len(members) - 1):
                stamp_ns = row["received_ns"] if offset is None else row["source_ns"] - offset
                stamp = stamp_ns / 1e9
                hold = containing(holds, stamp)
                meta = row["metadata"]
                if hold is None or meta.get("startup_frame") or not meta.get("image_parameters_usable", True):
                    continue
                name = f'{hold["section"]}/rgb-{row["seq"]}.jpg'
                path = destination / name
                path.parent.mkdir(exist_ok=True)
                size = meta["width"], meta["height"]
                image = camera_image(payload, meta)
                image.save(path, quality=88, subsampling=2)
                hold["camera"].append(dict(t=relative(hold, stamp), path=name, w=size[0], h=size[1],
                                             mode=meta.get("demo_resolution"), seq=row["seq"]))
    return clock


def portable(output, runs):
    """Embed the same assets for a replay that opens directly from a local file."""
    runs = [dict(run) for run in runs]
    for run in runs:
        directory = output / run["id"]
        run["clips"] = {}
        for hold in run["holds"]:
            section = hold["section"]
            clip = json.loads((directory / f"{section}.json").read_text(encoding="utf-8"))
            for frame in clip["camera"]:
                data = base64.b64encode((directory / frame["path"]).read_bytes()).decode("ascii")
                frame["path"] = "data:image/jpeg;base64," + data
            run["clips"][section] = clip
    page = (output / "index.html").read_text(encoding="utf-8")
    css = (output / "replay.css").read_text(encoding="utf-8")
    script = (output / "replay.js").read_text(encoding="utf-8")
    encoded = json.dumps(runs, ensure_ascii=False, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    page = page.replace('<link rel="stylesheet" href="replay.css">', f"<style>\n{css}</style>")
    page = page.replace('  <script defer src="replay.js"></script>', '')
    page = page.replace("</body>", f"<script>\nwindow.OBSERVATION_RUNS = {encoded};\n{script}</script>\n</body>")
    temporary = output / "observation-replay.tmp"
    temporary.write_text(page, encoding="utf-8")
    temporary.replace(output / "observation-replay.html")


def export(args):
    run_id = args.run_id or args.archive.stem.removeprefix("baseline-").split("-")[-1]
    if not re.fullmatch(r"[0-9a-f]{5}", run_id):
        raise ValueError("Expected a baseline archive with its five-character run ID")
    destination = args.output / run_id
    destination.mkdir(parents=True, exist_ok=True)
    with tarfile.open(args.archive) as archive:
        folder = next(member.name.removeprefix(PREFIX).rsplit("/", 1)[0] for member in archive.getmembers()
                      if re.fullmatch(PREFIX + r"robot/20[^/]+/run_manifest\.json", member.name))
        manifest = read_json(archive, folder + "/run_manifest.json")
        commands = read_rows(archive, folder + "/drive_debug_commands.csv")
        holds = hold_windows(read_rows(archive, folder + "/drive_debug.csv"), commands)
        first_motion = next((float(row["t"]) for row in commands if
                             row["actuation_allowed"] == "1" and abs(float(row["target_mps"] or 0)) > .005),
                            holds[0]["brake"])
        depth_summary = read_json(archive, "depth/depth-summary.json", {})
        departure_start = depth_summary.get("departure_started_s")
        if departure_start is not None:
            holds[0]["start"] = min(holds[0]["start"], max(departure_start, first_motion - .3))
        series_rows(commands, holds)
        mount = acquisition(archive, holds, manifest["argv"])
        depth_unit_confirmed = depth_frames(archive, holds)
        camera_basis = camera_frames(archive, holds, destination, args.clock_archive)
        camera_closed = read_json(archive, "onboard-camera/completion.json", {}).get("closed", False)
    cards = []
    for hold in holds:
        section = hold["section"]
        for stream in ("camera", "depth", "lidar", "otos", "drive"):
            hold[stream].sort(key=lambda row: row["t"])
        counts = {stream: len(hold[stream]) for stream in ("camera", "depth", "lidar", "otos")}
        cards.append(dict(section=section, title=hold["title"], counts=counts,
                          estimatedDepth=sum(row["estimated"] for row in hold["depth"]),
                          at=round(hold["brake"] - first_motion, 3)))
        write_json(destination / f"{section}.json",
                   dict(**hold, mount=mount, cameraBasis=camera_basis, depthUnitConfirmed=depth_unit_confirmed))
    for asset in ("index.html", "replay.css", "replay.js"):
        shutil.copyfile(Path(__file__).with_name(asset), args.output / asset)
    index_path = args.output / "runs.json"
    index = json.loads(index_path.read_text(encoding="utf-8")) if index_path.exists() else []
    index = [entry for entry in index if entry["id"] != run_id]
    index.append(dict(id=run_id, label=args.label, note=args.note, cameraClosed=camera_closed, holds=cards))
    write_json(index_path.with_suffix(".tmp"), index)
    index_path.with_suffix(".tmp").replace(index_path)
    portable(args.output, index)
    print(json.dumps(index[-1], indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--label", required=True)
    parser.add_argument("--run-id", help="Five-character recorder ID for archives saved as robot.tar")
    parser.add_argument("--note", default="")
    parser.add_argument("--clock-archive", type=Path, help="Optional camera clock reference from the same Pi boot")
    export(parser.parse_args())
