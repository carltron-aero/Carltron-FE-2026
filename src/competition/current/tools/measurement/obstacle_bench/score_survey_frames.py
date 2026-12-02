"""Compare calibrated RGB and both depth cameras on synchronized survey frames."""

import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
import csv
import io
import json
import math
from pathlib import Path
import re
import tarfile

import numpy as np

from analyze_station import LENS, cv2, rgb_from_record, rotation, target_read
from analyze_obstacle_height import FX
from score_obstacle_holds import local_chroma, slots
from sen0581 import Parser
from session import read_records
from sign_height_observation import estimate, height_class, near_face, projected_columns, sample_colours
from survey_perception_models import depth_face, dynamic_floor, rgb_face


def nearest(stamps, t):
    i = min(bisect_left(stamps, t), len(stamps) - 1)
    return i - 1 if i and t - stamps[i-1] < stamps[i] - t else i


def clock_offset(rows):
    sample = min(rows, key=lambda row: row["pc_after_ns"] - row["pc_before_ns"])
    first, last = sample["pc_before_ns"], sample["pc_after_ns"]
    return (sample["pi_monotonic_ns"] - (first + last) / 2) / 1e9, (last - first) / 2e6


def read_pose(folder, offset, optical_lag_s=0.):
    rows = [json.loads(line)["pose"] for line in (folder/"optical-witness.jsonl").read_bytes().splitlines()]
    poses = np.array([(row["frame_host_ns"] / 1e9 + offset - optical_lag_s,
                       row["position_mm"][0] / 1000, row["position_mm"][1] / 1000,
                       math.radians(row["heading_deg"])) for row in rows if row["valid"]]).reshape(-1, 4)
    # Switching field cameras can deliver an older image after a newer one.
    _, indices = np.unique(poses[:, 0], return_index=True)
    return poses[indices]


def pose_at(poses, t):
    i = bisect_left(poses[:, 0], t)
    if i == 0 or i == len(poses):
        return None
    a, b = poses[i-1], poses[i]
    if not 0. < b[0] - a[0] <= .35:
        return None
    f = (t - a[0]) / (b[0] - a[0])
    return a[1:3] + (b[1:3] - a[1:3]) * f, a[3] + math.remainder(b[3] - a[3], 2*math.pi) * f


def read_depth(archive, members, side):
    name = "depth/depth-" + side
    rows = list(map(json.loads, archive.extractfile(members[name + ".jsonl"])))
    stamps = [row["received_monotonic_ns"] / 1e9 for row in rows]
    return stamps, rows, archive.extractfile(members[name + ".bin"])


def depth_at(stream, t):
    times, rows, packets = stream
    i = nearest(times, t)
    offset = times[i] - t
    if abs(offset) > .045:
        return None
    row = rows[i]
    packets.seek(row["offset"])
    packet, = Parser().feed(packets.read(row["bytes"]))
    if packet.frame_id != row["frame_id"]:
        raise ValueError("Depth journal index does not match payload")
    return np.frombuffer(packet.pixels, dtype=np.uint8).reshape(1, 100, 100), offset


def depth_projection(pose, goal, side):
    sign = 1 if side == "left" else -1
    xy, h = pose
    mount = np.array([.1741, sign*.02275])
    yaw = sign * math.radians(29)
    forward, lateral = (goal-xy-mount@rotation(h))@rotation(-h-yaw)
    return forward, lateral, mount, yaw


def depth_column(pose, goal, side):
    forward, lateral, _, _ = depth_projection(pose, goal, side)
    return float(49.5-FX*lateral/forward) if forward >= .18 else None


def depth_evidence(frame, pose, goal, side, calibration, floor_adjustment=None, *, trace=None):
    turn, floor = calibration
    forward, lateral, mount, yaw = depth_projection(pose, goal, side)
    if trace is not None:
        trace.update(forward_m=float(forward), bearing_deg=math.degrees(math.atan2(lateral, forward)))
    if frame is None or not .18 <= forward <= 1.65 or abs(lateral) > forward * math.tan(math.radians(33)):
        return {}
    readings, dt = frame
    match = target_read(readings, pose, goal, floor_adjustment or floor, axial=True, early_bias=.065,
                        sensor_offset=mount, sensor_yaw=yaw, turn=turn, minimum_frames=1, trace=trace)
    if match is None:
        return {}
    top, projected = match["top_mm"], match["projected_row_top_mm"]
    # A one-frame hypothesis. Require room for a pixel and floor-fit uncertainty
    # on both height estimates before treating it as exact class evidence.
    budget = 7 + 1000 * forward / 86.6
    row_height = (height_class((projected-budget)/1000,(projected+budget)/1000)
                  if match["visible_behind_above"] >= .70 and match["component_pixels"] >= 12 else None)
    return dict(height_class=height_class((min(top, projected)-budget)/1000,
                                          (max(top, projected)+budget)/1000),
                row_height_class=row_height,
                top_mm=top, row_top_mm=projected,
                measured_axial_m=match["measured_axial_m"], slot_centre_axial_m=forward,
                background_above=match["visible_behind_above"], dt_ms=dt*1000)


def load_lidar(archive, members):
    scans = []
    # The caller uses a hash-verified archive collected by this survey.
    for name, member in sorted(members.items()):
        if not re.fullmatch(r"acquisition_\d+\.npz", name):
            continue
        with np.load(io.BytesIO(archive.extractfile(member).read()), allow_pickle=True) as chunk:
            for row in chunk["frames"]:
                if row["stream"] != "lidar_ros" or not row["ros_now_s"] or not row["header_stamp_ns"]:
                    continue
                start = row["received_t"] + (row["header_stamp_ns"]/1e9 - row["ros_now_s"]) + .034
                scans.append((start + row["scan_time"]/2, start, row))
    scans.sort(key=lambda entry: entry[0])
    return [entry[0] for entry in scans], scans


def rays_at(lidar, poses, t):
    times, scans = lidar
    if not times:
        return None
    mid, start, row = scans[nearest(times, t)]
    if abs(mid-t) > .045:
        return None
    ranges = np.asarray(row["ranges"])
    usable = np.flatnonzero(np.isfinite(ranges) & (ranges >= row["range_min"]) & (ranges <= row["range_max"]))
    stamps = start + usable * row["time_increment"]
    if not len(usable) or pose_at(poses, stamps[0]) is None or pose_at(poses, stamps[-1]) is None:
        return None
    xy = np.column_stack([np.interp(stamps, poses[:,0], poses[:, column]) for column in (1,2)])
    heading = np.interp(stamps, poses[:,0], np.unwrap(poses[:,3]))
    origins = xy + .0975 * np.column_stack((np.cos(heading), np.sin(heading)))
    bearing = heading + row["angle_min"] + usable * row["angle_increment"]
    directions = np.column_stack((np.cos(bearing), np.sin(bearing)))
    return (origins, directions, ranges[usable]), mid, float(row["received_t"])


def lidar_evidence(rays, goal, *, trace=None, shortlist=False):
    if rays is None:
        return None
    origins, directions, distances = rays
    delta = goal-origins
    if shortlist and trace is None:
        # A line outside the square's perpendicular projection cannot hit it.
        # The slab test below still decides all retained beam intersections.
        across = delta[:, 0]*directions[:, 1]-delta[:, 1]*directions[:, 0]
        possible = abs(across) <= .025*(abs(directions[:, 0])+abs(directions[:, 1]))+1e-10
        delta, directions, distances = delta[possible], directions[possible], distances[possible]
    with np.errstate(divide="ignore", invalid="ignore"):
        lower, upper = (delta-.025)/directions, (delta+.025)/directions
    parallel = abs(directions) < 1e-10
    near_axis = np.where(parallel, -np.inf, np.minimum(lower, upper))
    far_axis = np.where(parallel, np.inf, np.maximum(lower, upper))
    near = np.maximum(near_axis[:, 0], near_axis[:, 1])
    far = np.minimum(far_axis[:, 0], far_axis[:, 1])
    intersects = ((near > 0) & (far > near)
                  & ~(parallel & (abs(delta) > .025)).any(axis=1))
    hit_mask = intersects & (distances >= near-.030) & (distances <= far+.030)
    clear_mask = intersects & (distances > far+.075)
    blocked_mask = intersects & (distances < near-.040)
    if trace is not None:
        trace.update(intersects=intersects, hit=hit_mask, clear=clear_mask, blocked=blocked_mask, near=near)
    hits, clears, blocked = (int(mask.sum()) for mask in (hit_mask, clear_mask, blocked_mask))
    action = ("occupied_plane" if hits >= 3 else
              "clear_plane" if clears >= 2 and hits == blocked == 0 else "unknown")
    return dict(action=action, hits=hits, clearing=clears, blocked=blocked)


def grounded_height(img, lens, centre, heading, rgb, *, trace=None):
    """Check whether colour support extends from the estimated top toward the base."""
    if not rgb.get("class"):
        return None
    distance = np.linalg.norm(centre)
    angle = math.atan2(centre[1], centre[0])
    rays = angle + math.atan2(.025, distance)*np.r_[np.linspace(-.52,.52,9),-1.95,1.95]
    directions = np.column_stack((np.cos(rays), np.sin(rays)))
    ranges = near_face(directions[:9], centre, -heading)
    horizontal = directions*np.r_[ranges, np.median(ranges), np.median(ranges)][:,None]
    heights = np.linspace(.012, rgb["height_m"]-.006, 19)
    pixels = projected_columns(horizontal, heights, lens)
    values, valid = sample_colours(img, pixels, lens["image_support"])
    channel = values[:,:,int(rgb["colour"] == "green")]
    contrast = channel[:,:9] - np.maximum(0., channel[:,9:].max(axis=1))[:,None]
    supported = (contrast >= .095) & valid[:,:9] & valid[:,9:].all(axis=1)[:,None]
    continuous = (supported.sum(axis=0) >= 14) & (supported[:5].sum(axis=0) >= 3)
    if trace is not None:
        trace.update(pixels=pixels, valid=valid, supported=supported, continuous=continuous, heights=heights)
    return rgb["class"] if continuous.sum() >= 5 else None


def score(folder, clock_samples, bench, layout_path, optical_lag_s=0., *, full_azimuth=False,
          camera_height_m=None, onboard_rest_holds=False):
    offset, clock_half_rtt = clock_offset(clock_samples)
    poses = read_pose(folder, offset, optical_lag_s)
    lens = json.loads(LENS.read_bytes())
    if camera_height_m is not None:
        lens["fixed_height_m"] = camera_height_m
    floors = json.loads(bench.read_bytes())["floors"]
    truth = {tuple(value[:2]): (key, value[2], value[3])
             for key, value in json.loads(layout_path.read_bytes())["layout"].items()}
    targets = [(name, np.round(point + 1.5, 3)) for section in ("bottom","left","top","right")
               for name, point in slots(section)]
    scores = []
    exposure = Counter()
    with tarfile.open(folder/"robot.tar") as archive:
        members = {m.name.removeprefix("./"): m for m in archive if m.isfile()}
        rest_holds = (json.load(archive.extractfile(members["completion.json"])).get("demo_observations", ())
                      if onboard_rest_holds else ())
        cmd = next(m for name, m in members.items() if re.fullmatch(r"robot/20[^/]+/drive_debug_commands\.csv", name))
        with io.TextIOWrapper(archive.extractfile(cmd), encoding="utf-8") as handle:
            commands = list(csv.DictReader(handle))
        command_times = [float(row["t"]) for row in commands]
        status = next(m for name, m in members.items() if re.fullmatch(r"robot/20[^/]+/drive_debug\.csv", name))
        with io.TextIOWrapper(archive.extractfile(status), encoding="utf-8") as handle:
            debug = list(csv.DictReader(handle))
        debug_times = [float(row["t"]) for row in debug]
        streams = {side: read_depth(archive, members, side) for side in floors}
        lidar = load_lidar(archive, members)
        offsets = []
        for name, member in members.items():
            if re.fullmatch(r"onboard-camera/clocks-\d+\.ctr", name):
                for _, payload in read_records(archive.extractfile(member)):
                    row = json.loads(payload)
                    if "boottime_ns" in row:
                        offsets.append(row["boottime_ns"]-(row["monotonic_before_ns"]+row["monotonic_after_ns"])/2)
        if not offsets:
            raise ValueError("The onboard camera clock was not recorded")
        camera_offset = np.median(offsets)
        previous = -math.inf
        for name, member in sorted(members.items()):
            if not re.fullmatch(r"onboard-camera/camera-\d+\.ctr", name):
                continue
            for record, payload in read_records(archive.extractfile(member)):
                meta = record["metadata"]
                if not meta.get("image_parameters_usable"):
                    continue
                exposure[str(meta["control_metadata"].get("ExposureTime"))] += 1
                t = (record["source_ns"] - camera_offset) / 1e9
                if not command_times[0] <= t <= command_times[-1]:
                    continue
                command = commands[nearest(command_times, t)]
                speed = abs(float(command["motion_speed_feedback_mps"] or 0))
                mode = "moving" if speed >= .12 else ("hold" if speed <= .035
                       and command["reason"] == "demo_observation_hold" else None)
                if mode == "moving" and t - previous < .19:
                    continue
                pose = pose_at(poses, t)
                pose_reference = "optical"
                if pose is None and mode == "hold":
                    hold = next((entry for entry in rest_holds
                                 if entry["rest_t"] <= t <= entry["rest_verified_through_t"]), None)
                    if hold is not None:
                        xy = np.array([hold["rear_axle_x_m"], hold["rear_axle_y_m"]]) + 1.5
                        pose = xy, math.radians(hold["heading_deg"])
                        pose_reference = "onboard_rest"
                if pose is None or mode is None:
                    continue
                previous = t
                section = debug[nearest(debug_times,t)]["demo_observation_section"] if mode == "hold" else None
                xy, h = pose
                img = rgb_from_record({**meta, "colour_space": meta["color_space"]}, payload)
                depth = {side: depth_at(stream, t) for side, stream in streams.items()}
                floor_models = {side: dynamic_floor(sample[0],*floors[side]) if sample else None
                                for side,sample in depth.items()}
                scan = rays_at(lidar, poses, t) if pose_reference == "optical" else None
                rays, sweep_s, sweep_received_s = scan if scan is not None else (None, None, None)
                depth_received_s = {side: float(t + sample[1]) for side, sample in depth.items()
                                    if sample is not None}
                inputs_ready_s = max(record["available_ns"] / 1e9,
                                     sweep_received_s or t, *depth_received_s.values())
                for slot, goal in targets:
                    local = (goal-xy)@rotation(-h)-[.0975+lens["parameters"][7],0.]
                    distance = float(np.linalg.norm(local))
                    if not .18 <= distance <= 1.75 or (not full_azimuth and local[0] < .05):
                        continue
                    rgb = estimate(img, lens, local, -h, maximum_range_m=1.75)
                    colour = rgb.get("colour") or local_chroma(img, local, -h, lens)
                    grounded = grounded_height(img, lens, local, h, rgb)
                    face = rgb_face(img,lens,local)
                    readings = {side: depth_evidence(frame, pose, goal, side, floors[side])
                                for side, frame in depth.items()}
                    dynamic = {side: (depth_evidence(frame,pose,goal,side,floors[side],floor_models[side])
                                     if floor_models[side] else readings[side])
                               for side,frame in depth.items()}
                    solid_faces = {side: depth_face(frame,pose,goal,side,floors[side],floor_models[side])
                                   for side,frame in depth.items()}
                    support = {r["height_class"] for r in readings.values() if r.get("height_class")}
                    agree = rgb.get("class") if colour and support == {rgb.get("class")} else None
                    sign, height, expected_colour = truth.get(tuple(goal), (None, None, None))
                    scores.append(dict(robot_s=float(t), inputs_ready_s=inputs_ready_s,
                                       depth_received_s=depth_received_s, sweep_midpoint_s=sweep_s,
                                       slot=slot, sign=sign, height_mm=height,
                                       expected_colour=expected_colour, mode=mode, speed_mps=speed,
                                       rear_axle_m=xy.tolist(), heading_deg=math.degrees(h),
                                       bearing_deg=math.degrees(math.atan2(local[1],local[0])),
                                       exposure_us=meta["control_metadata"].get("ExposureTime"),
                                       hold_section=section, pose_reference=pose_reference, grounded_rgb_class=grounded,
                                       rgb_face=face, tof_dynamic=dynamic, floor_models=floor_models,
                                       tof_face=solid_faces,
                                       range_m=distance, colour=colour, rgb_class=rgb.get("class"),
                                       rgb_height_mm=1000*rgb["height_m"] if "height_m" in rgb else None,
                                       agreement=agree, tof=readings, lidar=lidar_evidence(rays, goal)))
        for _, _, stream in streams.values():
            stream.close()
    coverage = defaultdict(Counter)
    expected_heights = {50:"short",100:"standard",150:"tall"}
    for row in scores:
        key = f'{row["sign"] or "empty"}:{row["mode"]}'
        counts = coverage[key]
        counts["observations"] += 1
        if row["lidar"]:
            counts["lidar_"+row["lidar"]["action"]] += 1
        options = {"colour": row["colour"], "rgb_class": row["rgb_class"],
                   "grounded_rgb_class": row["grounded_rgb_class"],
                   "rgb_face": row["rgb_face"].get("height_class"),
                   "left": row["tof"]["left"].get("height_class"), "right": row["tof"]["right"].get("height_class"),
                   "left_dynamic": row["tof_dynamic"]["left"].get("height_class"),
                   "right_dynamic": row["tof_dynamic"]["right"].get("height_class"),
                   "left_face": row["tof_face"]["left"].get("height_class"),
                   "right_face": row["tof_face"]["right"].get("height_class"),
                   "left_row": row["tof_dynamic"]["left"].get("row_height_class"),
                   "right_row": row["tof_dynamic"]["right"].get("row_height_class"),
                   "agreement": row["agreement"]}
        for name, label in options.items():
            expected = row["expected_colour"] if name == "colour" else expected_heights.get(row["height_mm"])
            outcome = "missing" if label is None else ("correct" if label == expected else "wrong")
            counts[f"{name}_{outcome}"] += 1
    return dict(clock_half_rtt_ms=clock_half_rtt, optical_lag_ms=optical_lag_s*1000,
                full_azimuth=full_azimuth, camera_height_m=lens["fixed_height_m"],
                onboard_rest_holds=onboard_rest_holds,
                optical_poses=len(poses), usable_exposures=exposure,
                sampling_interval_s=.19, coverage=dict(coverage), observations=scores)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--clock", type=Path)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--layout", type=Path, required=True)
    parser.add_argument("--optical-lag-ms", type=float, default=0.)
    parser.add_argument("--full-azimuth", action="store_true",
                        help="Evaluate all RGB bearings in the calibrated image support.")
    parser.add_argument("--camera-height-m", type=float,
                        help="Use a measured lens height for the projection comparison.")
    parser.add_argument("--onboard-rest-holds", action="store_true",
                        help="Score camera images in optically untracked verified rest windows as diagnostics.")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    clock = args.clock or args.folder/"clock-exchanges.json"
    result = score(args.folder, json.loads(clock.read_bytes()), args.calibration, args.layout,
                   args.optical_lag_ms/1000, full_azimuth=args.full_azimuth,
                   camera_height_m=args.camera_height_m, onboard_rest_holds=args.onboard_rest_holds)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
