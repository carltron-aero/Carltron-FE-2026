"""Replay the old and area-registered height fits on identical depth packets."""

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, deque
import json
from pathlib import Path

from serve_full_perception import FLOOR_MODELS, Recording
from depth_area_shape import depth_area_shape
from depth_height_templates import depth_height_templates
from export_perception_inspector import depth_neighbourhood
from score_survey_frames import cv2, depth_projection, nearest, rotation
from slot_evidence import CLASSES


def compare_packet(run, side, packet, target, *, old=True, lateral_constraint=None, assume_missing_clears=False,
                   floor_model="packet"):
    pose, _ = run.depth_pose(side, packet)
    if pose is None:
        return {}, {}
    goal = run.targets[target]
    _, _, offset, yaw = depth_projection(pose, goal, side)
    codes, floor, _ = run.cluster_floor(side, packet, floor_model)
    area, axial, above = depth_neighbourhood(codes, pose, goal, side, floor, {})
    origin = pose[0]+offset@rotation(pose[1])
    trace = {}
    fit = depth_area_shape(codes, axial, above, area, origin, pose[1]+yaw, goal, run.island,
                           slots=run.template_slots, lateral_constraint=lateral_constraint,
                           assume_missing_clears=assume_missing_clears, trace=trace)
    before = depth_height_templates(codes, axial, area, pose, origin, yaw, goal, run.island) if old else {}
    if "area_shape_floor" in trace:
        fit["floor_outside_area"] = int((trace["area_shape_floor"] & ~above).sum())
    return before, fit


def totals(rows, key):
    counts = Counter()
    for row in rows:
        actual = row.get(key)
        expected = row["expected_mm"]
        outcome = ("unresolved" if actual is None else "empty_wrong" if expected is None else
                   "correct" if actual == expected else "wrong")
        counts[outcome] += 1
    return dict(counts)


def first_repeat(rows, key):
    """Describe two agreeing, distinct packets before a decision deadline."""
    recent = deque()
    for row in rows:
        stamp = row["received_s"]
        while recent and stamp-recent[0]["received_s"] > .22:
            recent.popleft()
        if row.get(key):
            recent.append(row)
            if len(recent) >= 2 and stamp-recent[0]["received_s"] >= .035 and len({r[key] for r in recent}) == 1:
                return dict(class_mm=row[key], received_s=stamp, supporting_packets=len(recent))
    return None


def sign_c_windows(run, deadlines, floor_model="packet"):
    times = run.depth["right"][0]
    for record in deadlines:
        if record["target"] != "C" or not record["depth_visible"] or not record["deadline_s"]:
            continue
        start = record["depth_visible"]["time_s"]+run.start
        finish = record["deadline_s"]+run.start
        rows = []
        for index in range(bisect_left(times, start), bisect_right(times, finish)):
            old, current = compare_packet(run, "right", index, "C", floor_model=floor_model)
            rows.append(dict(received_s=round(times[index]-run.start, 5), expected_mm=150,
                             old=CLASSES.get(old.get("height_class")), area=CLASSES.get(current.get("height_class"))))
        yield dict(run=run.archive_name, lap=record["lap"], deadline_s=record["deadline_s"], rows=rows,
                   old_summary=totals(rows, "old"), area_summary=totals(rows, "area"),
                   old_first_repeat=first_repeat(rows, "old"), area_first_repeat=first_repeat(rows, "area"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--analysis", required=True, type=Path)
    parser.add_argument("--calibration", required=True, type=Path)
    parser.add_argument("--baseline", required=True, type=Path)
    parser.add_argument("--deadlines", required=True, type=Path)
    parser.add_argument("--archive", required=True, type=Path, action="append")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--assume-missing-clears", action="store_true",
                        help="Also score an ablation that treats missing pixels as distant")
    parser.add_argument("--floor-history-directory", type=Path)
    parser.add_argument("--floor-model", choices=FLOOR_MODELS, default="packet")
    args = parser.parse_args()
    if args.floor_model != "packet" and args.floor_history_directory is None:
        parser.error("The selected floor model needs the prepared history files")
    cv2.setNumThreads(1)
    baseline = json.loads(args.baseline.read_bytes())["depth"]
    deadlines = json.loads(args.deadlines.read_bytes())["runs"]
    rows, c, examples = [], [], []
    for archive in args.archive:
        history = args.floor_history_directory/(archive.name+".json") if args.floor_history_directory else None
        run = Recording(archive, args.analysis, args.calibration, depth_lag_ms=60., rgb_projection="aligned",
                        floor_history=history)
        for row in baseline:
            if row["run"] == run.archive_name:
                side = row["camera"]
                packet = nearest(run.depth[side][0], run.camera[row["frame"]-1].stamp)
                _, fit = compare_packet(run, side, packet, row["target"], old=False, floor_model=args.floor_model)
                rows.append(dict(run=row["run"], frame=row["frame"], camera=side, target=row["target"],
                                 expected_mm=row["expected_mm"], range_m=row["range_m"], old=row["template_class"],
                                 area=CLASSES.get(fit.get("height_class")), candidate=fit.get("candidate_mm")))
                if args.assume_missing_clears:
                    _, missing = compare_packet(run, side, packet, row["target"], old=False, assume_missing_clears=True,
                                                floor_model=args.floor_model)
                    rows[-1]["missing_as_clear"] = CLASSES.get(missing.get("height_class"))
        c.extend(sign_c_windows(run, deadlines[run.archive_name]["opportunities"], args.floor_model))
        if archive.name.endswith("d08a8f"):
            for frame in (510, 516, 520, 524, 543, 557):
                stamp = run.camera[frame-1].stamp
                packet = nearest(run.depth["right"][0], stamp)
                old, fit = compare_packet(run, "right", packet, "C", floor_model=args.floor_model)
                examples.append(dict(frame=frame, time_s=round(stamp-run.start, 4), old=old, area=fit))
        print(archive.name, len(rows), flush=True)
        summaries = {}
        for name, values in (("all", rows), ("at_least_90cm", [row for row in rows if row["range_m"] >= .90]),
                             ("C_before_90cm", [row for window in c for row in window["rows"]])):
            summaries[name] = dict(n=len(values), old=totals(values, "old"), area=totals(values, "area"))
            if args.assume_missing_clears and name != "C_before_90cm":
                summaries[name]["missing_as_clear"] = totals(values, "missing_as_clear")
        report = dict(floor_model=args.floor_model, summary=summaries, depth=rows, examples=examples, C_windows=c)
        partial = args.output.with_suffix(".tmp")
        partial.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False)+"\n", encoding="utf-8")
        partial.replace(args.output)


if __name__ == "__main__":
    main()
