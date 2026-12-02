"""Compare retained slot, colour and height evidence by the same per-lap deadline."""

import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
from statistics import median

from replay_approach_evidence import DEADLINES
from slot_evidence import CLASSES


def repeat(stamps, count, *, spacing=.065, window=.55):
    """Return the first time that distinct, recent samples agreed."""
    ordered = sorted(set(stamps))
    first = 0
    for end, stamp in enumerate(ordered):
        while stamp-ordered[first] > window:
            first += 1
        if end-first+1 >= count and stamp-ordered[first] >= spacing:
            return stamp
    return None


def votes(rows, label, key):
    return [row["t"] for row in rows if row.get(key) == label]


def nearby_scan(stamps, witness):
    return repeat([stamp for stamp in stamps if abs(stamp-witness) <= .40], 2, window=.35) is not None


def jointly_repeat(a, b, a_count, b_count, *, first_spacing=.065):
    """Require two qualified sources with observations from the same view interval."""
    for stamp in sorted(set(a+b)):
        xa = [time for time in a if stamp-.55 <= time <= stamp]
        xb = [time for time in b if stamp-.55 <= time <= stamp]
        if repeat(xa, a_count, spacing=first_spacing) is not None and repeat(xb, b_count) is not None:
            return stamp
    return None


def stable_positions(rows, position, tolerance, count):
    stamps = []
    for row in rows:
        witness = position(row)
        cluster = [old["t"] for old in rows if row["t"]-.40 <= old["t"] <= row["t"]
                   and math.dist(witness, position(old)) <= tolerance]
        if repeat(cluster, count, window=.40) is not None:
            stamps.append(row["t"])
    return stamps


def separated_short_edge(row, colour):
    edges = [e for e in row["edges"] if e["colour"] == colour and e.get("separated_edge_class") == "short"
             and e.get("gap_background_pct", 0) >= 25 and e["gap_width_px"] >= 4
             and e["gap_end_mm"] >= 85 and e["floor_contrast"] >= .20]
    stamp = jointly_repeat([e["t"] for e in edges], row["clearing"], 3, 2)
    if stamp is not None and not nearby_scan(row["lidar"], stamp):
        return stamp
    return None


def tall_view_geometry(row, colour):
    """Compare a floor-connected RGB edge at the slot with an edge beyond the wall."""
    readings = [e for e in row["edges"] if e["colour"] == colour and e.get("height_class") == "tall"
                and e.get("colour_score", 0) >= .13 and e["width_px"] >= 8
                and abs(e["offset_mm"]) <= 90 and e["background_range_m"]-e["edge_range_m"] >= .22]
    for end in readings:
        observations = [e for e in readings if end["t"]-2.8 <= e["t"] <= end["t"]]
        if len(observations) < 7 or not nearby_scan(row["lidar"], end["t"]):
            continue
        by_range = sorted(observations, key=lambda e: e["edge_range_m"])
        near, far = by_range[:3], by_range[-3:]
        if median(e["edge_range_m"] for e in far)-median(e["edge_range_m"] for e in near) < .28:
            continue
        # The observed elevation above the lens can also be projected to
        # the wall. A fixed edge should have the same inferred height over
        # the approach, even as its distance and angular size change.
        def wall_height(edge):
            return 86.2+(edge["top_mm"]-86.2)*edge["background_range_m"]/edge["edge_range_m"]

        near_top, far_top = (median(e["top_mm"] for e in group) for group in (near, far))
        face_drift = abs(near_top-far_top)
        wall_drift = abs(median(map(wall_height, near))-median(map(wall_height, far)))
        if 138 <= near_top <= 165 and 138 <= far_top <= 165 and face_drift <= 10 and wall_drift >= face_drift+10:
            return end["t"], round(face_drift, 1), round(wall_drift, 1)
    return None


def candidate(row):
    depth = [d for d in row["depth"] if not d["ambiguous_slot"] and d["placement_score"] >= .48]
    confirmed_depth = [d for d in depth if d["height_class"] and d["margin"] >= .085]
    placed = [d["t"] for d in depth if d["points"] >= 9 and d["floor_columns"] >= 2
              and (d["height_class"] or d["tall_lower_bound"] or d["clearing_columns"] >= 2)]
    nearby = [d for d in depth if d["points"] >= 7 and d["floor_columns"] >= 3
              and d["placement_score"] >= .55 and math.hypot(*d["offset_mm"]) <= 140]
    footprint = stable_positions(nearby, lambda item: item["offset_mm"], 30, 2)
    scan = repeat(row["lidar"], 2, window=.35)
    slot = row["slot"]
    if slot is None and scan is not None:
        slot = dict(value=True, time_s=scan, source="repeated LiDAR at native receipt times")
    colour = row["colour"]
    colour_votes = {}
    for label in ("red", "green"):
        matching_floor = [r["t"] for r in row["rgb"] if r["floor"].get("colour") == label]
        matching_face = [r["t"] for r in row["rgb"] if r["face"].get("colour") == label
                         and r["face"]["contrast"] >= .11 and abs(r["face"]["lateral_mm"]) <= 20]
        other = [r["t"] for r in row["rgb"] if r["floor"].get("colour") not in (None, label)]
        evidence = sorted(set(matching_floor+matching_face))
        with_depth = jointly_repeat(evidence, placed, 3, 2)
        faces = [r for r in row["rgb"] if r["face"].get("colour") == label
                 and abs(r["face"]["lateral_mm"]) <= 30]
        if with_depth is None and slot and colour is None:
            weak_faces = [r["t"] for r in faces if r["face"]["contrast"] >= .085]
            with_depth = jointly_repeat(weak_faces, placed, 4, 2)
        dense_faces = stable_positions([r for r in faces if r["face"]["contrast"] >= .20],
                                       lambda item: (item["face"]["lateral_mm"],), 35, 4)
        with_scan = next((stamp for stamp in row["lidar"]
                          if any(0 <= stamp-face_stamp <= 1.25 for face_stamp in dense_faces)
                          and repeat([time for time in row["lidar"] if stamp-.24 <= time <= stamp], 2) is not None), None)
        if with_depth is None and slot is None:
            floor_marks = [r for r in row["rgb"] if r["floor"].get("colour") == label
                           and r["floor"]["floor_contrast"] >= .20 and r["floor"]["width_px"] >= 6]
            stable_floor = stable_positions(floor_marks, lambda item: (item["floor"]["offset_mm"],), 30, 4)
            with_depth = min((max(rgb_t, depth_t) for rgb_t in stable_floor for depth_t in footprint
                              if abs(rgb_t-depth_t) <= .30), default=None)
        with_slot = repeat(evidence, 3)
        if with_slot is not None and slot and with_slot >= slot["time_s"]-.55 and not other:
            colour_votes[label] = max(with_slot, slot["time_s"]), False
        elif with_depth is not None and not other:
            colour_votes[label] = with_depth, True
        elif with_scan is not None and slot and not other:
            colour_votes[label] = with_scan, False
    if colour is None and len(colour_votes) == 1:
        label, (stamp, independent_placement) = next(iter(colour_votes.items()))
        if slot is None and independent_placement:
            slot = dict(value=True, time_s=stamp, source="repeated depth placement and RGB")
        colour = dict(value=label, time_s=stamp, source="repeated floor contrast or compact RGB face")

    heights = {}
    evidence = {}
    rgb_by_height = {}
    for label in CLASSES:
        depth_times = votes(confirmed_depth, label, "height_class")
        rgb_times = []
        for rgb in row["rgb"]:
            floor, face = rgb["floor"], rgb["face"]
            floor_matches = (floor.get("span_class", floor.get("height_class")) == label and
                             floor.get("width_px", 0) >= 4.5 and floor.get("colour_score", 0) >= .11)
            face_matches = face.get("height_class") == label and abs(face["lateral_mm"]) <= 20
            if colour and ((floor_matches and floor["colour"] == colour["value"]) or
                           (face_matches and face["colour"] == colour["value"])):
                rgb_times.append(rgb["t"])
        rgb_by_height[label] = rgb_times
        evidence[label] = dict(depth=len(depth_times), rgb=len(rgb_times))
        # Native depth runs at about 20 Hz. Both RGB samples and two
        # consecutive depth packets can agree before the range deadline.
        agreed = jointly_repeat(depth_times, rgb_times, 2, 2, first_spacing=.042)
        if agreed is not None and (label != "short" or not nearby_scan(row["lidar"], agreed)):
            heights[label] = agreed, "RGB and depth agree"

    tall = [d["t"] for d in depth if d["tall_lower_bound"]]
    evidence["tall"]["lower_bound"] = len(tall)
    lower_bound = repeat(tall, 3, spacing=.10)
    if lower_bound is not None and slot:
        heights["tall"] = lower_bound, "measured upper face rules out 50 and 100 mm"

    if "short" not in heights:
        short_stamp = jointly_repeat(rgb_by_height.get("short", []), row.get("clearing", []), 3, 2)
        if short_stamp is not None and slot and colour and not nearby_scan(row["lidar"], short_stamp):
            heights["short"] = short_stamp, "RGB height and measured LiDAR rays through the scan plane"

    for label in CLASSES:
        if label in heights or (label == "short" and scan is not None) or (label != "tall" and tall):
            continue
        if any(repeat(stamps, 3) is not None for other, stamps in rgb_by_height.items() if other != label):
            continue
        clear = [d["t"] for d in confirmed_depth if d["height_class"] == label and d["margin"] >= .14
                 and d["clearing_columns"] >= max(3, d["columns"]-1) and d["upper_conflict"] <= 1]
        stamp = repeat(clear, 3, spacing=.10)
        if stamp is not None and slot and (colour or scan is not None):
            heights[label] = stamp, "repeated depth silhouette with measured clearance"

    if lower_bound is not None:
        heights = {key: value for key, value in heights.items() if key == "tall"}
    view_fit = None
    if not row["height"] and not heights and slot and colour and row.get("edges"):
        if short := separated_short_edge(row, colour["value"]):
            heights["short"] = short, "separated RGB edge and measured LiDAR clearance"
        elif (view_fit := tall_view_geometry(row, colour["value"])) is not None:
            heights["tall"] = view_fit[0], "RGB top stays at the LiDAR-supported slot as range changes"
    height = row["height"]
    if height is None and len(heights) == 1 and slot:
        label, (stamp, source) = next(iter(heights.items()))
        height = dict(value=label, time_s=max(stamp, slot["time_s"], colour["time_s"] if "RGB" in source else stamp),
                      source=source)
    joint = row["joint"]
    if joint is None and slot and colour and height:
        joint = dict(time_s=max(a["time_s"] for a in (slot, colour, height)),
                     value=[colour["value"], height["value"]], source="qualified evidence retained for this approach")
    return dict(slot=slot, colour=colour, height=height, joint=joint, evidence=evidence, view_fit=view_fit,
                conflicting_height_candidates=sorted(heights) if len(heights) > 1 else [],
                depth_fits=len(depth), rgb_frames=len(row["rgb"]), lidar_sweeps=len(row["lidar"]))


def outcomes(row, result):
    truth = row["truth"]
    expected = dict(slot=True, colour=truth[0], height=truth[1], joint=truth) if truth else {}
    for key in ("slot", "colour", "height", "joint"):
        evidence = result.get(key)
        if evidence is None:
            yield key, "unresolved"
            continue
        assert evidence["time_s"] <= row["deadline_s"]+.001
        actual = evidence["value"]
        if key == "height":
            actual = CLASSES.get(actual, actual)
        if key == "joint":
            actual = [actual[0], CLASSES.get(actual[1], actual[1])]
        yield key, "empty_false" if not truth else "correct" if actual == expected[key] else "wrong"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--features", type=Path, required=True)
    parser.add_argument("--edges", type=Path, help="Optional supplemental RGB edge comparisons")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--partial", action="store_true")
    args = parser.parse_args()
    rows, summary, signs = [], defaultdict(Counter), defaultdict(Counter)
    for path in sorted(args.features.glob("*.json")):
        if path.stem.endswith(".plane"):
            continue
        plane_path = path.with_suffix(".plane.json")
        if not args.partial and not plane_path.is_file():
            raise ValueError(f"Missing plane clearance replay for {path.stem}")
        plane = {(row["lap"], row["target"]): row["clearing"]
                 for row in json.loads(plane_path.read_bytes())} if plane_path.is_file() else {}
        edges = {}
        if args.edges:
            edge_path = args.edges/path.name
            if edge_path.is_file():
                edges = {(row["lap"], row["target"]): row["edges"] for row in json.loads(edge_path.read_bytes())}
            elif not args.partial:
                raise ValueError(f"Missing RGB edge replay for {path.stem}")
        for row in json.loads(path.read_bytes()):
            row["clearing"] = plane.get((row["lap"], row["target"]), [])
            row["edges"] = edges.get((row["lap"], row["target"]), [])
            baseline = {key: row[key] for key in ("slot", "colour", "height", "joint")}
            retained = baseline.copy()
            if retained["joint"] is None and all(retained[key] for key in ("slot", "colour", "height")):
                retained["joint"] = dict(time_s=max(retained[key]["time_s"] for key in ("slot", "colour", "height")),
                                         value=[retained["colour"]["value"], retained["height"]["value"]])
            proposed = candidate(row)
            name = "development" if path.stem.endswith(("d08a8f", "4a9c35", "ac7046")) else "other runs"
            rows.append(dict(run=path.stem, lap=row["lap"], target=row["target"], truth=row["truth"],
                             deadline_s=row["deadline_s"], baseline=baseline, retained=retained, candidate=proposed))
            for method, result in (("baseline", baseline), ("retention only", retained), ("candidate", proposed)):
                for metric, outcome in outcomes(row, result):
                    key = metric+"_"+outcome
                    for split in ("all", name):
                        summary[split][method+"_"+key] += 1
                    signs[row["target"]][method+"_"+key] += 1
    if not args.partial:
        expected = json.loads(DEADLINES.read_bytes())["complete_summary"]
        for metric in ("slot", "colour", "height", "joint"):
            assert summary["all"]["baseline_"+metric+"_correct"] == expected["occupied_"+metric+"_correct"]
        assert len(rows) == expected["occupied_opportunities"]+expected["empty_opportunities"]
    report = dict(protocol=dict(
        deadline_m=.90, baseline=DEADLINES.name,
        cutoff="Sensor receipt at or before the saved deadline on each full lap",
        extra_evidence_lookback_s=4.0, rgb_minimum_sample_spacing_s=.060, depth_pose_offset_ms=60,
        separate_runs="All runs share sign placements. Development lists the three initial comparison runs.",
        decision_time="Supporting evidence time, with conflicts checked over the entire approach before the cutoff."),
        summary=summary, by_sign=signs, approaches=rows)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    for split, counts in summary.items():
        print(split, {key: n for key, n in counts.items() if key.endswith(("_correct", "_wrong", "_false"))})


if __name__ == "__main__":
    main()
