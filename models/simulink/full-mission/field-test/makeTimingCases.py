"""Build matched Simulink scenarios using physical LiDAR delivery logs."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
from statistics import median

from makeRuleCases import rule_cases
from makeSensorCases import comparisons


def read_scan_timing(path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        rows = list(csv.DictReader(stream))
    midpoints = sorted({float(row["scan_mid_t"]) for row in rows
                        if row["lidar_row_kind"] == "physical_scan" and row["scan_mid_t"]})
    applications = {}
    for row in rows:
        if row["lidar_row_kind"] != "worker_result_apply" or not row["scan_mid_t"] or not row["lidar_apply_enter_t"]:
            continue
        midpoint = float(row["scan_mid_t"])
        # The CSV row's t is stamped when diagnostics are assembled, after
        # application. Sample the entry to the result consumer instead.
        delivered = float(row["lidar_apply_enter_t"])
        if delivered >= midpoint:
            applications[midpoint] = min(delivered, applications.get(midpoint, delivered))
    if len(midpoints) < 2:
        raise ValueError("At least two physical scan timestamps are required.")
    origin = midpoints[0]
    delays = [applications[t]-t for t in midpoints if t in applications]
    if not delays:
        raise ValueError("No worker applications matched physical scan timestamps.")
    return {
        "sourceSha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "releaseField": "lidar_apply_enter_t",
        "scans": [[round(t-origin, 6),
                   round(applications[t]-origin, 6) if t in applications else None] for t in midpoints],
        "tailPeriodS": round(median(b-a for a, b in zip(midpoints, midpoints[1:])), 6),
        "tailDelayS": round(median(delays), 6),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--record", nargs=2, action="append", metavar=("LABEL", "SCAN_LOG"), required=True)
    parser.add_argument("--layout-seed", type=int, help="use the rule draw for this seed")
    args = parser.parse_args()
    base = next(comparisons()) if args.layout_seed is None else next(rule_cases(args.layout_seed, 1))
    # Match scene and odometry. Disable scan noise so dropped or extra scans
    # cannot change the subsequent noise stream between timing conditions.
    base.update(measureScanTiming=True, scanNoiseM=0., dropBeamFraction=0., stopAtContact=True)
    scenarios = [dict(base, id="steady-step")]
    for label, path in args.record:
        if not label.replace("-", "").isalnum() or label in {c["id"] for c in scenarios}:
            parser.error("record labels must be unique and use letters, numbers or hyphens")
        timing = read_scan_timing(Path(path))
        scenarios.append(dict(base, id=label, scanTiming=timing))
        used = sum(delivery is not None for _, delivery in timing["scans"])
        print(f"{label}: {used}/{len(timing['scans'])} scans paired with a worker application")
    args.output.write_text(json.dumps(scenarios, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
