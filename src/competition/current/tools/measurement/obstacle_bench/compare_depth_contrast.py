"""Compare measured-width depth contrast with the footprint-fit replay."""

import argparse
from bisect import bisect_right
from collections import Counter
import json
from pathlib import Path

from compare_depth_area_shape import compare_packet
from depth_contrast_shape import depth_contrast_shape
from export_perception_inspector import depth_neighbourhood
from replay_approach_evidence import ANALYSIS, CALIBRATION, DEADLINES, Recording, clearing_sweeps
from score_survey_frames import cv2, depth_projection, nearest, rotation, slots
from score_approach_evidence import jointly_repeat, nearby_scan
from slot_evidence import CLASSES


def contrast_packet(run, side, packet, target, *, radius_m=.20):
    pose, _ = run.depth_pose(side, packet)
    if pose is None:
        return {}
    goal = run.targets[target]
    forward, lateral, mount, yaw = depth_projection(pose, goal, side)
    if forward <= 0 or forward > 2.1 or abs(lateral) > .70*forward+.20:
        return {}
    codes, floor, _ = run.cluster_floor(side, packet)
    area, axial, above = depth_neighbourhood(codes, pose, goal, side, floor, {}, radius_m=radius_m)
    return depth_contrast_shape(codes, axial, above, area, pose[0]+mount@rotation(pose[1]), pose[1]+yaw,
                                goal, slots=run.template_slots)


def summary(rows, key):
    outcomes = Counter()
    for row in rows:
        vote, expected = row[key], row["expected_mm"]
        outcome = ("unresolved" if vote is None else "false_empty" if expected is None else
                   "correct" if vote == expected else "wrong")
        outcomes[outcome] += 1
    return dict(outcomes)


def inspect_selected(run):
    comparisons = []
    for index, stamp in enumerate(run.depth["right"][0]):
        elapsed = stamp-run.start
        if not 47.50 <= elapsed <= 50.02:
            continue
        old, contrast = compare_packet(run, "right", index, "G", old=False)[1], contrast_packet(run, "right", index, "G")
        comparisons.append(dict(receipt_s=round(elapsed, 4), frame=nearest(run.times["rgb"], stamp)+1, expected_mm=150,
                                area=CLASSES.get(old.get("height_class")),
                                contrast=CLASSES.get(contrast.get("height_class")),
                                contrast_detail=contrast, area_detail=old))
    return comparisons


def unresolved_approach(run, row, window):
    saved = row["candidate"]
    target = row["target"]
    end = row["deadline_s"]+run.start
    duration = min(4., row["deadline_s"]-window["approach_start_s"])
    depth = {key: [] for key in CLASSES}
    for side, (times, _, _) in run.depth.items():
        for index in range(bisect_right(times, end-duration), bisect_right(times, end)):
            fit = contrast_packet(run, side, index, target)
            if label := fit.get("height_class"):
                depth[label].append(times[index]-run.start)
    rgb = {key: [] for key in CLASSES}
    for stamp, index in run.recent("rgb", end, duration):
        read = run.floor_rgb(index, target)
        label = read.get("span_class", read.get("height_class"))
        if (label and read.get("colour") == saved["colour"]["value"]
                and read["width_px"] >= 4.5 and read.get("colour_score", 0) >= .11):
            rgb[label].append(stamp-run.start)
    supported = [(label, stamp) for label in CLASSES
                 if (stamp := jointly_repeat(depth[label], rgb[label], 2, 2, first_spacing=.042)) is not None]
    if any(label == "short" for label, _ in supported):
        clearance = clearing_sweeps(run, window)
        hits = [stamp-run.start for stamp, index in run.recent("lidar", end, duration)
                if (item := run.lidar_slot(index, target)) is not None and item["supported"]]
        supported = [(label, stamp) for label, stamp in supported if label != "short"
                     or (not nearby_scan(hits, stamp) and nearby_scan(clearance, stamp))]
    decision = None
    if len(supported) == 1:
        label, stamp = supported[0]
        decision = dict(height_mm=CLASSES[label], time_s=round(max(stamp, saved["slot"]["time_s"], saved["colour"]["time_s"]), 5))
    return dict(run=run.archive_name, lap=row["lap"], target=target, truth=row["truth"], deadline_s=row["deadline_s"],
                decision=decision, depth={key: len(values) for key, values in depth.items()},
                rgb={key: len(values) for key, values in rgb.items()})


def evaluate_approaches(archive_root, baseline, already_loaded):
    saved = json.loads(baseline.read_bytes())
    by_run = {}
    for row in saved["approaches"]:
        evidence = row["candidate"]
        if not evidence["joint"] and evidence["slot"] and evidence["colour"]:
            by_run.setdefault(row["run"], []).append(row)
    deadlines = json.loads(DEADLINES.read_bytes())["runs"]
    additions = []
    for name, rows in sorted(by_run.items()):
        run = already_loaded.get(name) or Recording(archive_root/name, ANALYSIS, CALIBRATION,
                                                     depth_lag_ms=60., rgb_projection="aligned")
        windows = {(w["target"], w["lap"]): w for w in deadlines[name]["opportunities"]}
        for row in rows:
            target = row["target"]
            if target not in run.targets:
                for section in ("bottom", "left", "top", "right"):
                    run.targets.update({"empty-"+key: point+1.5 for key, point in slots(section)})
            additions.append(unresolved_approach(run, row, windows[(target, row["lap"])]))
    outcomes = Counter()
    for row in additions:
        if row["decision"] is None:
            outcomes["unresolved"] += 1
        else:
            assert row["decision"]["time_s"] <= row["deadline_s"]+.001
            outcome = ("false_empty" if row["truth"] is None else "correct"
                       if row["decision"]["height_mm"] == row["truth"][1] else "wrong")
            outcomes[outcome] += 1
    baseline_joint = saved["summary"]["all"]["candidate_joint_correct"]
    return dict(previous_joint=baseline_joint, joint_with_contrast=baseline_joint+outcomes["correct"],
                new_outcomes=outcomes, approaches=additions)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--only", nargs="+", help="Archive suffixes")
    parser.add_argument("--approach-baseline", type=Path, help="Check unresolved approaches for RGB and contrast agreement")
    args = parser.parse_args()
    cv2.setNumThreads(1)
    baseline = json.loads((ANALYSIS/"checked-floor-depth-fit-20261126.json").read_bytes())["depth"]
    names = {row["run"] for row in baseline}
    matched, examples, loaded = [], [], {}
    for folder in sorted(args.archive_root.iterdir()):
        if folder.name not in names and not folder.name.endswith("-fac694"):
            continue
        if args.only and not folder.name.endswith(tuple(args.only)):
            continue
        run = Recording(folder, ANALYSIS, CALIBRATION, depth_lag_ms=60., rgb_projection="aligned")
        if args.approach_baseline:
            loaded[folder.name] = run
        for row in baseline:
            if row["run"] != folder.name:
                continue
            side = row["camera"]
            if row["frame"] > len(run.camera):
                continue
            stamp = run.camera[row["frame"]-1].stamp
            packet = nearest(run.depth[side][0], stamp)
            fit = contrast_packet(run, side, packet, row["target"])
            matched.append(dict(row, contrast=CLASSES.get(fit.get("height_class")),
                                contrast_mm=fit.get("top_mm"), contrast_width=fit.get("width_mm"),
                                upper_separation=fit.get("upper_separation"), upper_coverage=fit.get("coverage")))
        if folder.name.endswith("-fac694"):
            examples = inspect_selected(run)
        print(folder.name, len(matched), len(examples), flush=True)
    comparison = {}
    for label, items in [("all", matched), ("at_least_90cm", [x for x in matched if x["range_m"] >= .9]),
                         ("G_fac694_window", examples),
                         *[(str(mm), [row for row in matched if row["expected_mm"] == mm]) for mm in (50,100,150)]]:
        comparison[label] = dict(n=len(items), area=summary(items, "area"), contrast=summary(items, "contrast"))
    approach = evaluate_approaches(args.archive_root, args.approach_baseline, loaded) if args.approach_baseline else None
    args.output.write_text(json.dumps(dict(summary=comparison, depth=matched, G_fac694=examples, approach_replay=approach),
                                     allow_nan=False, indent=2)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()
