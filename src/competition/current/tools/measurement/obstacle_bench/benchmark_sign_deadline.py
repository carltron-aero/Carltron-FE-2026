"""Measure separate and joint slot, colour and height evidence by a lap deadline."""

import argparse
from collections import Counter
import csv
import io
import json
from pathlib import Path
import tarfile

import numpy as np

from serve_full_perception import Recording
from depth_height_templates import rectangle_entries
from score_survey_frames import cv2, depth_projection, rotation, slots
from sign_height_observation import projected_columns, rgb_sample_visibility
from slot_evidence import CLASSES
from analyze_obstacle_height import FX, FY


RANGE_TARGET_M = .90


def lap_intervals(run):
    with tarfile.open(run.tar) as tar:
        member = next((entry for entry in tar if entry.name.endswith("/drive_debug.csv") and entry.size), None)
        if member is None:
            return []
        rows = list(csv.DictReader(io.TextIOWrapper(tar.extractfile(member))))
    navigated = [row for row in rows if float(row.get("race_navigation_start_t") or 0.) > 0.]
    if not navigated:
        return []
    begin = min(float(navigated[0]["race_navigation_start_t"]), run.start)
    intervals = []
    count = int(navigated[0]["race_full_gate_pass_count"])
    for row in navigated:
        gate = int(row["race_full_gate_pass_count"])
        if gate > count:
            finish = float(row["t"])
            intervals.append((begin, finish, True))
            begin, count = finish, gate
    # A stopped experiment can contain a useful but incomplete lap.
    if not intervals:
        finish = min(float(navigated[-1]["t"]), run.camera[-1].stamp)
        if finish-begin > 2.:
            intervals.append((begin, finish, False))
    return intervals


def camera_origins(run, pose):
    xy, heading = pose
    orient = rotation(heading)
    offsets = [[.0975+run.lens["parameters"][7], 0.]]
    offsets.extend([[.1741, .02275], [.1741, -.02275]])
    return xy+np.asarray(offsets)@orient


def visible_rays(origin, z, points, h, walls):
    rays = points-origin
    blocked = np.zeros(len(rays), dtype=bool)
    for centre, upper, height in walls:
        t = rectangle_entries(origin, rays, centre, upper)
        crossing = np.clip(t, 0., 1.)
        blocked |= (t < .975) & ((z+crossing*(h-z)) <= height)
    return ~blocked


def visible_shape(run, pose, target):
    goal = np.asarray(run.course[target][:2])
    h = run.course[target][2]/1000
    field = np.asarray(run.island)
    walls = [(field[:2], field[2:], .100)]
    for other, row in run.course.items():
        if other != target:
            centre = np.asarray(row[:2])
            walls.append((centre-.025, centre+.025, row[2]/1000))
    origins = camera_origins(run, pose)
    normal = goal-origins[0]
    normal /= max(np.linalg.norm(normal), 1e-9)
    points = goal+np.array([-.018, 0., .018])[:, None]*np.array([-normal[1], normal[0]])
    rgb_h = run.lens["fixed_height_m"]
    heights = [.025, h]
    rgb_view = (points-origins[0])@rotation(-pose[1])
    pixels = projected_columns(rgb_view, np.array(heights), run.lens)
    edge, cap = rgb_sample_visibility(pixels, run.lens["image_support"])
    visible = [bool(np.count_nonzero(~(edge[i] | cap[i]) & visible_rays(origins[0], rgb_h, points, height, walls)) >= 2)
               for i, height in enumerate(heights)]
    depth = []
    for origin, side in zip(origins[1:], ("left", "right")):
        if side not in run.depth:
            continue
        _, _, _, yaw = depth_projection(pose, goal, side)
        local = (points-origin)@rotation(-pose[1]-yaw)
        f = np.maximum(local[:, 0], .001)
        columns = 49.5-FX*local[:, 1]/f
        top = 49.5-FY*(h-.018)/f
        in_frame = (local[:, 0] > .1) & (columns >= 1) & (columns <= 98) & (top >= 1) & (top <= 98)
        if np.count_nonzero(in_frame & visible_rays(origin, .018, points, h, walls)) >= 2:
            depth.append(side)
    return dict(rgb_colour=visible[0], rgb_top=visible[1], depth_top=depth)


def series(run, start, finish, period):
    for deadline in np.arange(start+.02, finish, period):
        pose, _ = run.pose(deadline)
        if pose is not None:
            origins = camera_origins(run, pose)
            yield float(deadline), pose, origins


def opportunity(run, target, points, lap_start, period, replay):
    goal = run.targets[target]
    t = np.array([row[0] for row in points])
    range_m = np.array([np.min(np.linalg.norm(row[2][1:]-goal, axis=1)) for row in points])
    on_lap = np.flatnonzero(t >= lap_start)
    if not len(on_lap) or range_m[on_lap].min() > RANGE_TARGET_M:
        return None
    closest = int(on_lap[np.argmin(range_m[on_lap])])
    early = np.flatnonzero((range_m[:closest] >= RANGE_TARGET_M)
                          & (range_m[1:closest+1] < RANGE_TARGET_M))
    result = dict(target=target, nearest_m=round(float(range_m[closest]), 3),
                  deadline_s=None, rgb_visible=None, depth_visible=None, joint=None,
                  colour=None, height=None, slot=None, checks=0, passage_s=float(t[closest]))
    if not len(early):
        return dict(result, exclusion="Pass already inside threshold at the first qualified pose")
    end = int(early[-1])
    if t[end+1]-t[end] > .35:
        return dict(result, exclusion="Pose gap spans the 90 cm deadline")
    result["deadline_s"] = round(float(np.interp(RANGE_TARGET_M, range_m[end:end+2][::-1], t[end:end+2][::-1])-run.start), 3)
    # A sign near the lap timing gate can become visible before that gate.
    # Begin a fresh approach after the preceding outward crossing of 90 cm.
    exited = np.flatnonzero((range_m[:end] < RANGE_TARGET_M) & (range_m[1:end+1] >= RANGE_TARGET_M))
    first = int(exited[-1])+1 if len(exited) else 0
    desired = np.flatnonzero((range_m[:end+1] >= RANGE_TARGET_M) & (range_m[:end+1] <= 2.10))
    desired = desired[desired >= first]
    result["approach_start_s"] = round(float(t[first]-run.start), 3)
    visible = {}
    is_known = target in run.course
    if is_known:
        for i in desired:
            sight = visible_shape(run, points[i][1], target)
            visible[i] = sight
            for key, active in (("rgb_visible", sight["rgb_colour"]), ("depth_visible", bool(sight["depth_top"]))):
                if active and result[key] is None:
                    result[key] = dict(time_s=round(t[i]-run.start, 3), range_m=round(float(range_m[i]), 3))
    if not replay:
        return result
    checks = [i for i in desired if not is_known or visible[i]["rgb_colour"] or visible[i]["depth_top"]]
    last = None
    for i in checks:
        if last is not None and t[i]-last < period-.0001 and i != checks[-1]:
            continue
        last = t[i]
        evidence = run.early_evidence(target, t[i], since=t[first], colour_candidates=False)
        result["checks"] += 1
        colour, height = evidence["colour"], CLASSES.get(evidence.get("height_class"))
        slot = bool(evidence["lidar_presence"] or evidence["depth_presence"])
        found = dict(time_s=round(t[i]-run.start, 3), range_m=round(float(range_m[i]), 3))
        for key, value in (("colour", colour), ("height", height), ("slot", slot), ("joint", [colour, height] if colour and height and slot else None)):
            if value and result[key] is None:
                result[key] = dict(found, value=value)
        if result["joint"] is not None:
            break
    return result


def empty_controls(run):
    for section in ("bottom", "left", "top", "right"):
        vacant = {name: np.round(point+1.5, 3) for name, point in slots(section)
                  if all(np.linalg.norm(point+1.5-goal) > .12 for goal in run.targets.values())}
        if vacant:
            name = min(vacant, key=lambda key: min(np.linalg.norm(vacant[key]-goal) for goal in run.targets.values()))
            run.targets["empty-"+name] = vacant[name]


def audit(run, replay, period):
    result = []
    empty_controls(run)
    laps = lap_intervals(run)
    if not laps:
        return []
    points = list(series(run, laps[0][0], laps[-1][1], .10))
    previous = {}
    for number, (start, end, complete) in enumerate(laps, 1):
        for target in run.targets:
            interval = [row for row in points if previous.get(target, -np.inf) < row[0] < end]
            record = opportunity(run, target, interval, start, period, replay)
            if record:
                previous[target] = record.pop("passage_s")
                truth = run.course.get(target)
                result.append(dict(record, lap=number, complete_lap=complete,
                                   truth=[truth[3], truth[2]] if truth else None))
    return result


def summary(rows):
    answer = Counter()
    for row in rows:
        status = "occupied" if row["truth"] else "empty"
        if row["deadline_s"] is None:
            answer[status+"_no_deadline"] += 1
            continue
        answer[status+"_opportunities"] += 1
        if row["rgb_visible"]:
            answer["rgb_geometric_opportunity"] += 1
        if row["depth_visible"]:
            answer["depth_geometric_opportunity"] += 1
        if row["rgb_visible"] and row["depth_visible"]:
            answer["rgb_and_depth_geometric_opportunity"] += 1
        for key, expected in (("colour", row["truth"][0] if row["truth"] else None),
                              ("height", row["truth"][1] if row["truth"] else None),
                              ("slot", bool(row["truth"])), ("joint", row["truth"])):
            if evidence := row[key]:
                answer[f'{status}_{key}_{"correct" if evidence["value"] == expected else "wrong"}'] += 1
    return dict(answer)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, action="append", required=True)
    parser.add_argument("--analysis", type=Path, required=True)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--period", type=float, default=.60)
    parser.add_argument("--geometry-only", action="store_true")
    args = parser.parse_args()
    if args.period <= 0:
        parser.error("Decision check period must be positive")
    cv2.setNumThreads(1)
    runs = {}
    for path in args.archive:
        try:
            run = Recording(path, args.analysis, args.calibration, depth_lag_ms=60., rgb_projection="aligned")
        except (ValueError, OSError, KeyError) as exc:
            runs[path.name] = dict(unavailable=str(exc))
        else:
            rows = audit(run, not args.geometry_only, args.period)
            runs[path.name] = dict(summary=summary(rows), opportunities=rows)
        print(path.name, runs[path.name].get("summary", runs[path.name].get("unavailable")), flush=True)
        temporary = args.output.with_suffix(".tmp")
        temporary.write_text(json.dumps(dict(distance_reference="nearest front depth lens to slot centre",
            range_deadline_m=RANGE_TARGET_M, period_s=args.period, geometry_only=args.geometry_only, runs=runs),
            ensure_ascii=False, indent=2, allow_nan=False)+"\n", encoding="utf-8")
        temporary.replace(args.output)


if __name__ == "__main__":
    main()
