"""Search the whole slot grid from native recordings before loading scoring labels."""

import argparse
from bisect import bisect_right
from collections import Counter
from functools import lru_cache
import json
import math
from pathlib import Path

import numpy as np

from benchmark_sign_deadline import camera_origins
from compare_depth_area_shape import compare_packet
from compare_depth_contrast import contrast_packet
from replay_approach_evidence import ANALYSIS, CALIBRATION, DEADLINES, Recording, cv2
from replay_edge_geometry import edge_observations
from score_approach_evidence import candidate, jointly_repeat, nearby_scan, outcomes
from score_survey_frames import depth_projection, lidar_evidence, rotation
from slot_evidence import CLASSES
from survey_perception_models import rgb_face
from sparse_camera_colour import NativeRGBGrid


CHECK_INTERVAL_S = .25
HISTORY_S = 4.
KEYS = ("slot", "colour", "height", "joint")


def accepted_floor_height(floor):
    if floor.get("colour") and floor.get("width_px", 0) >= 4.5 and floor.get("colour_score", 0) >= .11:
        return floor.get("span_class", floor.get("height_class"))
    return None


def depth_indices(run, side, start, end):
    times = run.depth[side][0]
    return range(bisect_right(times, start), bisect_right(times, end))


class Features:
    def __init__(self, run, *, cropped_rgb=False, quick_floor=False):
        self.run = run
        self.cropped_rgb = cropped_rgb
        self.quick_floor = quick_floor
        self.native_index = None
        self.native_grid = None
        self.rgb_times, self.rgb_indices = [], []
        for stamp, index in zip(*run.available["rgb"]):
            if not self.rgb_times or stamp-self.rgb_times[-1] >= .060:
                self.rgb_times.append(stamp)
                self.rgb_indices.append(index)

    @lru_cache(maxsize=8192)
    def rgb(self, index, target, prefer_floor=False):
        run = self.run
        frame = run.camera[index]
        pose, _ = run.rgb_pose(frame.stamp, frame.available)
        if pose is None:
            return None
        goal = run.targets[target]
        xy, heading = pose
        local = (goal-xy)@rotation(-heading)-[.0975+run.lens["parameters"][7], 0.]
        if not .55 <= np.linalg.norm(local) <= 2.15:
            return None
        if self.cropped_rgb and index != self.native_index:
            self.native_grid = run.rgb_grid(index) if self.quick_floor else NativeRGBGrid(*run.camera_payload(index))
            self.native_index = index
        sampler = self.native_grid.sample if self.cropped_rgb else None
        floor = (run.floor_rgb_sample(index, target, sampler=sampler, quick_reject=self.quick_floor, pose=pose)
                 if sampler else run.floor_rgb(index, target))
        if floor.get("status") in ("wall_blocks_slot", "near_island_corner"):
            return None
        if prefer_floor and accepted_floor_height(floor):
            return dict(t=frame.available, frame=index+1, floor=floor, face={})
        face = rgb_face(None,run.lens,local,sampler=sampler) if sampler else rgb_face(run.image(index)[0],run.lens,local)
        if floor.get("colour") or face.get("colour"):
            return dict(t=frame.available, frame=index+1, floor=floor, face=face)
        return None

    @lru_cache(maxsize=8192)
    def depth(self, side, index, target):
        run = self.run
        pose, _ = run.depth_pose(side, index)
        if pose is None:
            return None
        forward, lateral, _, _ = depth_projection(pose, run.targets[target], side)
        if not .48 <= forward <= 2.10 or abs(lateral) > .70*forward+.10:
            return None
        fit = compare_packet(run, side, index, target, old=False)[1]
        return dict(fit, t=run.depth[side][0][index]) if "candidate_mm" in fit else None

    @lru_cache(maxsize=4096)
    def clear(self, index, target):
        sweep, _ = self.run.registered_sweep(index)
        return sweep is not None and lidar_evidence(sweep[0], self.run.targets[target])["action"] == "clear_plane"

    @lru_cache(maxsize=8192)
    def contrast(self, side, index, target):
        return contrast_packet(self.run, side, index, target).get("height_class")

    def window(self, target, start, end, retained):
        run = self.run
        laser = list(run.recent("lidar", end, end-start))
        depth = [row for side in run.depth for index in depth_indices(run, side, start, end)
                 if (row := self.depth(side, index, target)) is not None]
        rgb = [row for index in self.rgb_indices[bisect_right(self.rgb_times, start):bisect_right(self.rgb_times, end)]
               if (row := self.rgb(index, target)) is not None]
        evidence = dict(retained, target=target, depth=sorted(depth, key=lambda row: row["t"]), rgb=rgb,
                        lidar=[stamp for stamp, index in laser
                               if (row := run.lidar_slot(index, target)) and row["supported"]],
                        clearing=[stamp for stamp, index in laser if self.clear(index, target)])
        evidence["edges"] = edge_observations(run, evidence)
        return evidence

    def fallback(self, target, start, end, evidence, colour):
        run = self.run
        depth = {label: [] for label in CLASSES}
        for side in run.depth:
            for index in depth_indices(run, side, start, end):
                if label := self.contrast(side, index, target):
                    depth[label].append(run.depth[side][0][index])
        rgb = {label: [] for label in CLASSES}
        for stamp, index in run.recent("rgb", end, end-start):
            read = run.floor_rgb(index, target)
            label = read.get("span_class", read.get("height_class"))
            if label and read.get("colour") == colour and read["width_px"] >= 4.5 and read.get("colour_score", 0) >= .11:
                rgb[label].append(stamp)
        supported = []
        for label in CLASSES:
            stamp = jointly_repeat(depth[label], rgb[label], 2, 2, first_spacing=.042)
            if stamp is not None and (label != "short" or (not nearby_scan(evidence["lidar"], stamp)
                                                           and nearby_scan(evidence["clearing"], stamp))):
                supported.append(label)
        return CLASSES[supported[0]] if len(supported) == 1 else None


def search(run):
    """Make decisions at fixed ticks using only evidence available by each tick."""
    features = Features(run)
    targets = list(run.targets)
    centres = np.array([run.targets[target] for target in targets])
    published = {target: [] for target in targets}
    retained = {target: dict.fromkeys(KEYS) for target in targets}
    since = {target: run.start for target in targets}
    approached = set()
    end = max(stamps[-1] for stamps in run.times.values())
    checked = Counter()
    for now in np.arange(run.start, end, CHECK_INTERVAL_S):
        pose, _ = run.pose(now, now)
        if pose is None:
            continue
        ranges = np.min(np.linalg.norm(camera_origins(run, pose)[1:, None, :]-centres[None, :, :], axis=2), axis=0)
        for target, distance in zip(targets, ranges):
            if distance < .88:
                approached.add(target)
            if target in approached and distance > 1.0:
                approached.remove(target)
                retained[target] = dict.fromkeys(KEYS)
                since[target] = now
            state = retained[target]
            if state["joint"] or not .52 <= distance <= 2.15:
                continue
            start = max(since[target], now-HISTORY_S)
            base = run.early_evidence(target, now, since=start, colour_candidates=False)
            depth_hint = base.get("observations", 0) > 0
            if not (state["slot"] or base["lidar_support"] or depth_hint):
                continue
            checked[target] += 1
            seed = dict(state)
            if base["lidar_presence"] or base["depth_presence"]:
                seed["slot"] = seed["slot"] or dict(value=True, time_s=now, source="recent range evidence")
                if base["colour"]:
                    seed["colour"] = seed["colour"] or dict(value=base["colour"], time_s=now, source="recent RGB agreement")
                if base.get("height_class"):
                    seed["height"] = seed["height"] or dict(value=CLASSES[base["height_class"]], time_s=now, source="recent depth agreement")
            evidence = features.window(target, start, now, seed)
            result = candidate(evidence)
            if result["slot"] and result["colour"] and not result["joint"]:
                if height := features.fallback(target, start, now, evidence, result["colour"]["value"]):
                    result["height"] = dict(value=height, time_s=now, source="repeated depth contrast and RGB")
                    result["joint"] = dict(value=[result["colour"]["value"], height], time_s=now,
                                           source=result["height"]["source"])
            changes = {}
            for key in KEYS:
                if result[key] is not None and state[key] is None:
                    entry = result[key].copy()
                    entry["time_s"] = float(now)
                    if key == "height":
                        entry["value"] = CLASSES.get(entry["value"], entry["value"])
                    if key == "joint":
                        colour, height = entry["value"]
                        entry["value"] = [colour, CLASSES.get(height, height)]
                    state[key] = entry
                    changes[key] = dict(entry, time_s=round(float(now-run.start), 6))
            if changes:
                published[target].append(changes)
    return dict(slots={key: point.tolist() for key, point in run.targets.items()},
                checked=dict(checked), published=published)


def score(published, layout, windows):
    """Join the frozen labels and deadlines after decision generation."""
    centres = published["slots"]

    def match(point):
        slot = min(centres, key=lambda key: math.dist(centres[key], point))
        if math.dist(centres[slot], point) > .030:
            raise ValueError(f"Scoring target {point} is not on the configured slot grid")
        return slot

    signs = {name: match(values[:2]) for name, values in layout.items()}
    mapping = dict(signs, **{"Empty control": "right_40_100"})
    mapping.update({"empty-"+slot: slot for slot in centres})
    results = []
    counts = Counter()
    for row in windows:
        if not row["complete_lap"] or row["deadline_s"] is None:
            continue
        name = row["target"]
        slot = mapping[name]
        result = dict.fromkeys(KEYS)
        for event in published["published"][slot]:
            for key, decision in event.items():
                if result[key] is None and row["approach_start_s"] <= decision["time_s"] <= row["deadline_s"]:
                    result[key] = decision
        if joint := result["joint"]:
            # The joint publication carries the slot and both classes even
            # if a partial publication occurred before this scoring window.
            colour, height = joint["value"]
            for key, value in (("slot", True), ("colour", colour), ("height", height)):
                if result[key] is None:
                    result[key] = dict(joint, value=value)
        kind = "occupied" if row["truth"] else "empty"
        counts[kind] += 1
        for key, status in outcomes(row, result):
            counts[f"{kind}_{key}_{status}"] += 1
        results.append({**row, "slot_id": slot, "result": result})
    # Check every nominal empty location, including slots without a frozen
    # 90 cm scoring window. Any publication counts even if later withdrawn.
    empty = set(centres)-set(signs.values())
    false = {slot: events for slot, events in published["published"].items() if slot in empty and events}
    return dict(counts=dict(counts), approaches=results, empty_slots=len(empty), any_time_false=false)


def write(path, document):
    pending = path.with_suffix(".tmp")
    pending.write_text(json.dumps(document, separators=(",", ":"), allow_nan=False)+"\n", encoding="utf-8")
    pending.replace(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive-root", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("suffixes", nargs="*")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cv2.setNumThreads(1)
    for path in sorted(args.archive_root.glob("eight-sign-drive-*")):
        if args.suffixes and not path.name.endswith(tuple(args.suffixes)):
            continue
        raw_path = args.output/(path.name+".decisions.json")
        if raw_path.exists():
            published = json.loads(raw_path.read_bytes())
        else:
            run = Recording(path, ANALYSIS, CALIBRATION, depth_lag_ms=60., rgb_projection="aligned",
                            pose_source="internal", search_all_slots=True)
            published = search(run)
            write(raw_path, published)
            # The feature caches hold references to their replay and buffers.
            for fn in (Features.rgb, Features.depth, Features.clear, Features.contrast,
                       run.image, run.registered_sweep, run.lidar_slot, run.depth_floor_sample,
                       run.depth_cluster, run.floor_rgb):
                fn.cache_clear()
        windows = json.loads(DEADLINES.read_bytes())["runs"].get(path.name, {}).get("opportunities", [])
        layout = json.loads((ANALYSIS/"station-line-geometry.json").read_bytes())["layout"]
        scored = score(published, layout, windows)
        write(args.output/(path.name+".scores.json"), scored)
        print(path.name, scored["counts"], "false empty slots anywhere", len(scored["any_time_false"]), flush=True)


if __name__ == "__main__":
    main()
