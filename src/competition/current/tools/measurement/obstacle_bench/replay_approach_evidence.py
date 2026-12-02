"""Collect independent optical evidence before the archived 0.90 m deadlines."""

import argparse
from bisect import bisect_left, bisect_right
import json
from pathlib import Path

import numpy as np

from compare_depth_area_shape import compare_packet
from score_survey_frames import cv2, depth_projection, lidar_evidence, rotation, slots
from serve_full_perception import Recording
from survey_perception_models import rgb_face


ANALYSIS = Path("output/measurement/obstacle-perception-20261125")
CALIBRATION = ANALYSIS.parent/"obstacle-height-campaign-20261125/both-086/comparison.json"
DEADLINES = ANALYSIS/"sign-90cm-per-lap-20261126.json"


def clearing_sweeps(run, approach):
    end = run.start+approach["deadline_s"]
    duration = min(4., approach["deadline_s"]-approach["approach_start_s"])
    goal = run.targets[approach["target"]]
    stamps = []
    for stamp, index in run.recent("lidar", end, duration):
        sweep, _ = run.registered_sweep(index)
        result = lidar_evidence(sweep[0], goal) if sweep is not None else None
        if result and result["action"] == "clear_plane":
            stamps.append(round(stamp-run.start, 5))
    return stamps


def observations(run, approach):
    target = approach["target"]
    goal = run.targets[target]
    end = run.start+approach["deadline_s"]
    start = max(run.start+approach["approach_start_s"], end-4.)
    lidar = [round(stamp-run.start, 5) for stamp, index in run.recent("lidar", end, end-start)
             if (result := run.lidar_slot(index, target)) is not None and result["supported"]]
    depth = []
    for side, (times, _, _) in run.depth.items():
        for index in range(bisect_left(times, start), bisect_right(times, end)):
            stamp = times[index]
            pose, _ = run.depth_pose(side, index)
            if pose is None:
                continue
            forward, lateral, _, _ = depth_projection(pose, goal, side)
            if not .48 <= forward <= 2.10 or abs(lateral) > .70*forward+.10:
                continue
            _, fit = compare_packet(run, side, index, target, old=False)
            if "candidate_mm" not in fit:
                continue
            depth.append(dict(t=round(stamp-run.start, 5), side=side, forward=round(float(forward), 3), **{
                key: fit[key] for key in ("candidate_mm", "height_class", "score", "margin", "placement_score",
                                          "points", "columns", "clearing_columns", "floor_columns", "upper_conflict",
                                          "ambiguous_slot", "tall_lower_bound", "unknown_above", "zero_above",
                                          "saturated_above", "far_above", "measured_above", "offset_mm", "scores")
            }))
    rgb = []
    last = -np.inf
    for available, index in run.recent("rgb", end, end-start):
        if available-last < .060:
            continue
        last = available
        frame = run.camera[index]
        pose, _ = run.rgb_pose(frame.stamp, frame.available)
        if pose is None:
            continue
        xy, heading = pose
        local = (goal-xy)@rotation(-heading)-[.0975+run.lens["parameters"][7], 0.]
        if not .55 <= np.linalg.norm(local) <= 2.15:
            continue
        measured = run.floor_rgb(index, target)
        if measured.get("status") in ("wall_blocks_slot", "near_island_corner"):
            continue
        face = rgb_face(run.image(index)[0], run.lens, local)
        if measured.get("colour") or face.get("colour"):
            rgb.append(dict(t=round(available-run.start, 5), frame=index+1,
                            floor={key: value for key, value in measured.items() if key != "colour_evidence"},
                            face={key: face[key] for key in ("colour", "height_class", "height_m", "contrast",
                                  "width_mm", "lateral_mm", "base_mm") if key in face}))
    return dict(approach, depth=sorted(depth, key=lambda row: row["t"]), rgb=rgb, lidar=lidar)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive-root", type=Path, required=True)
    parser.add_argument("--features", type=Path, required=True)
    parser.add_argument("--scan-plane", action="store_true", help="Add the separate plane-clearance witness")
    parser.add_argument("runs", nargs="*", help="Optional archive name suffixes")
    args = parser.parse_args()
    cv2.setNumThreads(1)
    args.features.mkdir(parents=True, exist_ok=True)
    for name, recorded in json.loads(DEADLINES.read_bytes())["runs"].items():
        if args.runs and not any(name.endswith(suffix) for suffix in args.runs):
            continue
        paths = [row for row in recorded.get("opportunities", []) if row["complete_lap"] and row["deadline_s"] is not None]
        if not paths:
            continue
        run = Recording(args.archive_root/name, ANALYSIS, CALIBRATION, depth_lag_ms=60., rgb_projection="aligned")
        for section in ("bottom", "left", "top", "right"):
            run.targets.update({"empty-"+name: point+1.5 for name, point in slots(section)})
        path = args.features/(name+(".plane" if args.scan_plane else "")+".json")
        if args.scan_plane:
            rows = [dict(target=row["target"], lap=row["lap"], clearing=clearing_sweeps(run, row)) for row in paths]
        else:
            rows = [observations(run, approach) for approach in paths]
        partial = path.with_suffix(".tmp")
        partial.write_text(json.dumps(rows, allow_nan=False, separators=(",", ":")), encoding="utf-8")
        partial.replace(path)
        print(name, len(rows), flush=True)


if __name__ == "__main__":
    main()
