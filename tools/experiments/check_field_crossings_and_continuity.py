"""Recount the planned Obstacle crossings and the logged Open power session."""

from collections import Counter, defaultdict
import csv
from datetime import datetime
import gzip
import json
import math
from pathlib import Path
from statistics import median

from check_candidate55_geometry import Sample, crossing_events


FIELD = Path(__file__).resolve().parents[2] / "docs/testing"


def rows(path):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def require(condition, label):
    if not condition:
        raise ValueError(label)


def check_obstacle():
    evidence = FIELD / "planned-obstacle"
    cards = {card["number"]: card for card in json.loads(
        (FIELD / "b53/layouts.json").read_bytes())["layouts"]}
    inventory = json.loads((FIELD / "b53/inventory.json").read_bytes())
    receipts = json.loads((evidence / "runs.json").read_bytes())["receipts"]
    poses = defaultdict(list)
    for row in rows(evidence / "qualified-poses.csv.gz"):
        t, x, y, yaw, sigma = (float(row[key]) for key in
                                ("pose_s", "x_m", "y_m", "yaw_rad", "xy_sigma_m"))
        require(all(map(math.isfinite, (t, x, y, yaw, sigma))), "Non-finite pose")
        poses[row["run"]].append(Sample(t, (x, y, yaw), int(row["source_line"]),
                                        int(row["segment"]), sigma=sigma))
    expected = Counter((f"{layout:02d}", direction)
                       for layout in range(4, 12) for direction in ("CW", "CCW"))
    first_starts = Counter((row["layout"], row["direction"]) for row in receipts
                           if row["candidate"] == 53)
    parks = Counter((row["layout"], row["direction"]) for row in receipts if row["parked"])
    require(first_starts == parks == expected and len(receipts) == 17, "Start and park matrix differs")
    claimed = iter(rows(evidence / "crossings.csv"))
    totals = Counter()
    held = []
    for row in receipts:
        run, build, layout, direction = (row[k] for k in ("run", "candidate", "layout", "direction"))
        require(row["manifest"] == inventory["packages"][str(build)]["manifest_sha256"],
                f"Package fingerprint differs for {run}")
        signal_path = FIELD / "b53" / inventory["runs"][run]["file"]
        capture = json.loads(gzip.decompress(signal_path.read_bytes()))
        receipt = capture["archive"]["pi_receipt"]
        direction_label = {"CW": "CLOCK", "CCW": "COUNTER"}[direction]
        require((receipt["candidate_manifest_sha256"], receipt["layout"],
                 receipt["detected_direction"], receipt["parked"]) ==
                (row["manifest"], layout, direction_label, row["parked"]), f"Receipt differs for {run}")
        if not row["parked"]:
            held.append((build, layout, direction))
            require(run not in poses, f"Unexpected scoring poses for held attempt {run}")
            continue
        samples = poses.pop(run)
        require(len(samples) == row["samples"] and
                all(a.t < b.t and a.line < b.line and a.segment <= b.segment
                    for a, b in zip(samples, samples[1:])), f"Invalid pose sequence in {run}")
        trigger = capture["startup"]["measurement_start_t"] - 0.6
        start = capture["clocks"]["race_navigation_start_t"]
        end = trigger + capture["clocks"]["race_ranking_time_s"]
        require(start <= samples[0].t <= samples[-1].t <= end, f"Pose outside drive window in {run}")
        card = cards[layout]
        result = crossing_events(samples, {"physical_bay": card["bay"], "direction": direction_label,
                                           "trigger_pi_s": trigger, "signs": card["signs"]}, field=3.0)
        require(result["laps_counted_from_sign_sequence"] == 3 and
                result["directional_plane_crossings"] == 3 * len(card["signs"]) and not result["rejected_brackets"],
                f"Incomplete crossings in {run}")
        for event in result["crossings"]:
            wanted = next(claimed, {})
            require((wanted.get("run"), wanted.get("sign"), wanted.get("lap"),
                     wanted.get("expected_side"), wanted.get("estimated_side")) ==
                    (run, event["sign"], str(event["lap"]), event["expected_side"], event["estimated_side"]),
                    f"Crossing row differs in {run}")
            require(all(math.isclose(float(wanted[key]), event[output], rel_tol=0, abs_tol=1e-8)
                        for key, output in (("elapsed_s", "elapsed_s"), ("offset_mm", "outward_signed_axle_offset_mm"))),
                    f"Crossing geometry differs in {run}")
            require(event["side_matches"], f"Wrong passing side in {run}: {event['sign']}")
            totals[build] += 1
    require(not poses and next(claimed, None) is None and held == [(53, "11", "CCW")],
            "Unexpected extra data or a different held attempt")
    require(totals == {53: 267, 55: 21}, "Crossing total differs")
    print("Obstacle: 15/16 Candidate 53 first starts parked. Candidate 55 parked on the Layout 11 retry.")
    print("Onboard axle reconstruction: 267/267 Candidate 53 and 21/21 Candidate 55 crossings on the required side.")


def check_power():
    evidence = FIELD / "field-evidence"
    starts = {row["run"]: row for row in rows(evidence / "open-power-runs.csv")}
    stops = rows(evidence / "stop-and-boot.csv")
    samples = defaultdict(list)
    for row in rows(evidence / "navigation-lidar-samples.csv"):
        value = float(row["lidar_arrival_rate_3s_hz"])
        require(math.isfinite(value) and value >= 0, "Invalid LiDAR rate")
        samples[row["run"]].append(value)
    require(len(starts) == len(stops) == len(samples) == len({row["run"] for row in stops}) == 16,
            "Power session coverage differs")
    boots = []
    for row in stops:
        run = row["run"]
        original = starts[run]
        for key in ("process_wall_time", "process_uptime_s"):
            require(row[key] == original[key], f"Start clock differs in {run}")
        require(row["race_phase"] == "free_done" and float(row["race_free_lap3_to_stationary_s"]) > 0,
                f"Missing third-lap stop in {run}")
        rates = samples[run]
        require(len(rates) == int(row["navigation_samples"]) and round(median(rates), 1) == 15.3,
                f"LiDAR sample total or median differs in {run}")
        boots.append(datetime.fromisoformat(row["process_wall_time"]).timestamp()
                     - float(row["process_uptime_s"]))
    spread = max(boots) - min(boots)
    require(round(spread, 2) == 0.72, "Inferred boot-time spread differs")
    print("Open: 16 logged third-lap stops, 0.72 s inferred boot-time spread, and per-drive median 15.3 LiDAR sweeps/s.")


if __name__ == "__main__":
    check_obstacle()
    check_power()
