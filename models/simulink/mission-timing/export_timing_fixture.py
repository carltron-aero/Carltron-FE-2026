"""Project two verified field archives onto the signals used by the model."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def read_run(root, analysis_name, writer):
    analysis_path = root / analysis_name
    analysis = json.loads(analysis_path.read_text(encoding="utf-8"))
    log, = (root / analysis["run"] / "robot").glob("*/drive_debug_commands.csv")
    bounds = analysis["score_bounds_s"]
    n = 0
    with log.open(encoding="utf-8", newline="") as source:
        for row in csv.DictReader(source):
            elapsed = float(row["t"]) - analysis["origin_s"]
            if not 0 <= elapsed < bounds["park"]:
                continue
            lap = 0
            if bounds["navigation"] <= elapsed < bounds["gate_times"][-1]:
                lap = 1 + sum(t <= elapsed for t in bounds["gate_times"])
            map_age = row["steering_tracking_map_age_s"]
            age_ms = float(map_age)*1000 if map_age else ""
            writer.writerow([analysis["run"].split("-")[-1], elapsed, lap, age_ms,
                             row["mission_safety_snapshot_age_ms"],
                             int(row["localization_coast"] in ("1", "True")),
                             row["motion_applied_mode"], row["reason"]])
            n += 1
    return {"run": analysis["run"], "rows": n, "mission_s": analysis["mission_s"],
            "origin_s": analysis["origin_s"], "bounds": bounds,
            "trace_sha256": hashlib.sha256(log.read_bytes()).hexdigest(),
            "analysis_sha256": hashlib.sha256(analysis_path.read_bytes()).hexdigest()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    args = parser.parse_args()
    output = Path(__file__).resolve().parent
    with (output / "timing.csv").open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["run", "elapsedS", "lap", "mapAgeMs", "snapshotAgeMs",
                         "loggedCoastRequest", "appliedMode", "loggedReason"])
        sources = [read_run(args.archive, name, writer)
                   for name in ("field-analysis.json", "38e16-analysis.json")]
    (output / "provenance.json").write_text(json.dumps(sources, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
