"""Replay alternative evidence rules on whole held-out field runs and slots."""

import argparse
from collections import Counter, defaultdict
import itertools
import json
import math
from pathlib import Path

from compare_survey_decisions import HEIGHTS, candidate, grouped_observations, prepared_observations


COLOURS = ("red", "green")
LABELS = tuple(HEIGHTS.values())
STATES = [("empty", "empty"), *itertools.product(COLOURS, LABELS)]
CATEGORIES = {"colour": COLOURS, "rgb_shape": LABELS, "left": LABELS, "right": LABELS,
              "lidar": ("clear_plane", "occupied_plane")}
METHODS = ("strict", "strict_longer_memory", "two_cues_with_veto", "likelihood_90", "likelihood_97")


def cues(row):
    frame = row["robot_s"]
    yield "colour", frame, row["colour"]
    yield "rgb_shape", frame, row["grounded_rgb_class"]
    for side, view in row["tof_dynamic"].items():
        yield side, row.get("depth_received_s", {}).get(side), view.get("height_class")
    yield "lidar", row.get("sweep_midpoint_s"), (row["lidar"] or {}).get("action")


def independent(rows):
    samples = defaultdict(dict)
    conflicts = defaultdict(set)
    for row in rows:
        for sensor, frame, label in cues(row):
            if frame is None or label not in CATEGORIES[sensor]:
                continue
            previous = samples[sensor].get(frame)
            if previous is not None and previous != label:
                conflicts[sensor].add(frame)
            samples[sensor][frame] = label
    return {sensor: Counter(label for frame, label in frames.items() if frame not in conflicts[sensor])
            for sensor, frames in samples.items()}


def truth_of(rows):
    row = rows[-1]
    return row["expected_colour"] or "empty", HEIGHTS.get(row["height_mm"], "empty")


def fit(training, excluded_slot):
    frequency = defaultdict(Counter)
    for encounter in training:
        if encounter[-1]["slot"] == excluded_slot:
            continue
        colour, height = truth_of(encounter)
        votes = independent(encounter)
        for sensor in CATEGORIES:
            label = colour if sensor == "colour" else height
            values = votes.get(sensor, {})
            size = sum(values.values())
            if not size:
                frequency[sensor, label][None] += 1
                continue
            for item, n in values.items():
                frequency[sensor, label][item] += n / size
    likelihood = {}
    for sensor, values in CATEGORIES.items():
        for label in ("empty", *(COLOURS if sensor == "colour" else LABELS)):
            counts = frequency[sensor, label]
            norm = sum(counts.values()) + .75 * (len(values) + 1)
            likelihood[sensor, label] = {v: math.log((counts[v] + .75) / norm) for v in values}
    return likelihood


def two_cues(votes):
    colour = votes.get("colour", Counter())
    shape = votes.get("rgb_shape", Counter())
    depth = votes.get("left", Counter()) + votes.get("right", Counter())
    lidar = votes.get("lidar", Counter())
    chroma, n = max(((c, colour[c]) for c in COLOURS), key=lambda x: x[1])
    if n < 3 or n < 3 * (sum(colour.values()) - n):
        return None
    for height in LABELS:
        if sum(depth[h] for h in LABELS if h != height) >= 2:
            continue
        if height == "short" and depth[height] >= 3 and lidar["occupied_plane"] == 0:
            if shape[height] >= 2 or lidar["clear_plane"] >= 2:
                return chroma, height
        elif height != "short" and shape[height] >= 3:
            if lidar["occupied_plane"] >= 3 or (depth[height] >= 3 and lidar["clear_plane"] <= 1):
                return chroma, height
    return None


def posterior(votes, likelihood):
    if sum(votes.get("colour", {}).values()) < 2 or not any(votes.get(s) for s in ("left", "right", "lidar")):
        return None
    scores = []
    for colour, height in STATES:
        value = math.log(.50 if colour == "empty" else .50 / 6)
        for sensor, counts in votes.items():
            label = colour if sensor == "colour" else height
            total = sum(counts.values())
            if not total:
                continue
            # A rapid sequence from one view supplies bounded extra evidence.
            # Colour and shape use the same image, so each has a reduced cap.
            cap = 1.6 if sensor in ("colour", "rgb_shape") else 2.1
            value += min(cap, .65 * total) * sum(n * likelihood[sensor, label][v]
                                                 for v, n in counts.items()) / total
        scores.append(value)
    best = max(range(len(STATES)), key=scores.__getitem__)
    colour, height = STATES[best]
    if colour == "empty":
        return None
    # Clearing LiDAR rays alone cannot distinguish a short sign from empty floor.
    if height == "short" and not any(votes.get(s, {}).get("short", 0) for s in ("left", "right")):
        return None
    confidence = 1 / sum(math.exp(x - scores[best]) for x in scores)
    return confidence, (colour, height)


def ready(row):
    return row.get("inputs_ready_s", row["robot_s"])


def run_encounter(group, likelihood, absent=()):
    released = {}
    window = []
    start = min(ready(row) for row in group)
    for incoming in sorted(group, key=ready):
        row = dict(incoming)
        if "lidar" in absent:
            row["lidar"] = None
        if "left" in absent or "right" in absent:
            row["tof_dynamic"] = {side: view for side, view in row["tof_dynamic"].items() if side not in absent}
        t = ready(row)
        window = [old for old in window if t-ready(old) <= 1.4]
        window.append(row)
        predictions = {}
        if "strict" not in released:
            predictions["strict"] = candidate([r for r in window if t-ready(r) <= .65])
        if "strict_longer_memory" not in released:
            predictions["strict_longer_memory"] = candidate(window)
        votes = independent(window)
        if "two_cues_with_veto" not in released:
            predictions["two_cues_with_veto"] = two_cues(votes)
        if result := posterior(votes, likelihood):
            confidence, hypothesis = result
            for name, threshold in (("likelihood_90", .90), ("likelihood_97", .97)):
                if confidence >= threshold and name not in released:
                    predictions[name] = hypothesis
        for name, answer in predictions.items():
            if answer:
                released[name] = dict(colour=answer[0], height=answer[1], after_s=round(t-start, 3),
                                      available_robot_s=t, mode=row["mode"], range_m=row["range_m"])
        if len(released) == len(METHODS):
            break
    return released


def benchmark(training_paths, evaluation_paths, profiles):
    training = [group for path in training_paths for group in grouped_observations(
        prepared_observations(path, True, False, 132, profiles))]
    result = {}
    learned = {}
    for path in evaluation_paths:
        groups = list(grouped_observations(prepared_observations(path, True, False, 132, profiles)))
        cases = {}
        for mode, absent in (("complete", ()), ("lidar_withheld", ("lidar",)),
                             ("left_tof_withheld", ("left",)), ("right_tof_withheld", ("right",)),
                             ("both_tof_withheld", ("left", "right"))):
            counts = {m: Counter() for m in METHODS}
            experiments = []
            for group in groups:
                slot = group[-1]["slot"]
                if slot not in learned:
                    learned[slot] = fit(training, slot)
                decisions = run_encounter(group, learned[slot], absent)
                expected = truth_of(group)
                for method in METHODS:
                    answer = decisions.get(method)
                    outcome = ("unresolved" if answer is None else "correct" if
                               (answer["colour"], answer["height"]) == expected else "wrong")
                    prefix = "empty" if expected[0] == "empty" else "occupied"
                    counts[method][f"{prefix}_{outcome}"] += 1
                experiments.append(dict(slot=slot, sign=group[-1]["sign"], expected=expected, decisions=decisions))
            cases[mode] = dict(counts=counts, encounters=experiments)
        result[path.stem] = cases
    return dict(training=[p.stem for p in training_paths], training_encounters=len(training),
                split="All training encounters of the evaluation slot excluded, plus all evaluation runs",
                evaluation=result)


def compare_hold_releases(evaluation, drive_paths):
    output = {}
    for key, drive_path in zip(evaluation, drive_paths, strict=True):
        drive = json.loads(drive_path.read_bytes())
        release = {item["section"]: item["release_t"] for item in drive["completion"]["demo_observations"]}
        signs = {}
        for encounter in evaluation[key]["complete"]["encounters"]:
            sign = encounter["sign"]
            if not sign:
                continue
            section = encounter["slot"].split("_", 1)[0]
            first = signs.setdefault(sign, dict(section=section, expected=encounter["expected"],
                                                hold_release_s=release[section], decisions={}))
            for method, decision in encounter["decisions"].items():
                at = decision["available_robot_s"]
                previous = first["decisions"].get(method)
                if previous is not None and at >= previous["available_robot_s"]:
                    continue
                first["decisions"][method] = dict(
                    decision, relative_to_hold_release_s=round(at-release[section], 3),
                    correct=(decision["colour"], decision["height"]) == first["expected"])
        output[key] = signs
    return output


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train", nargs="+", required=True, type=Path)
    parser.add_argument("--evaluate", nargs="+", required=True, type=Path)
    parser.add_argument("--depth-profile", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--drive-reports", nargs="+", type=Path,
                        help="Matching drive summaries in the same order as evaluation runs.")
    args = parser.parse_args()
    if set(map(Path.resolve, args.train)) & set(map(Path.resolve, args.evaluate)):
        parser.error("Evaluation runs must be separate from training runs")
    if args.drive_reports is not None and len(args.drive_reports) != len(args.evaluate):
        parser.error("Provide one drive summary per evaluation run")
    profile = {int(key): value for key, value in json.loads(args.depth_profile.read_bytes())["profiles"].items()}
    result = benchmark(args.train, args.evaluate, profile)
    if args.drive_reports:
        result["first_hold_release"] = compare_hold_releases(result["evaluation"], args.drive_reports)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
