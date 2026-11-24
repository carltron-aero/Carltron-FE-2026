"""Export two matched parking launch pairs for the offline replay."""

import argparse
import json
import math
from pathlib import Path
from statistics import median


def project_optical(case):
    optical = case["optical"]
    stationary = [row for row in optical if row[0] < 0]
    x0 = median(row[1] for row in stationary)
    y0 = median(row[2] for row in stationary)
    heading = case["lane"][2]
    return [[time, (x - x0) * math.cos(heading) + (y - y0) * math.sin(heading)]
            for time, x, y in optical]


def export_replay(study, destination):
    fixture = json.loads((study / "data/launch-fixture.json").read_bytes())
    results = json.loads((study / "launch-results.json").read_bytes())
    if results["run"] != fixture["run"]:
        raise ValueError("Fixture and MATLAB results must use the same run")
    cases = {case["cycle"]: case for case in fixture["cases"]}
    scores = {row["cycle"]: row for row in results["results"]}
    pairs = []
    for pair in results["matchedGeometryPairs"]:
        arms = []
        for cycle, variant in zip((pair["baselineCycle"], pair["preloadCycle"]),
                                  ("motion_launch", "preload_launch")):
            case = cases[cycle]
            row = scores[cycle]
            if case["variant"] != variant or case["stagingOffsetM"] != 0:
                raise ValueError(f"Unexpected policy or staging offset for cycle {cycle}")
            optical = project_optical(case)
            event = next(time for time, distance in optical if time >= 0 and distance >= 5)
            if not math.isclose(event, row["opticalMotionS"], abs_tol=1e-10):
                raise ValueError(f"Cycle {cycle} optical event does not match MATLAB")
            arms.append({
                "cycle": cycle,
                "duty": [[time, 100 * value] for time, value in case["applied"]],
                "optical": optical,
                "motionS": event,
                "predictionS": row["predictedMotionS"],
                "stopErrorMm": row["laneStopErrorMm"],
                "clearanceMm": row["bayMouthClearanceMm"],
            })
        saving = 1000 * (arms[0]["motionS"] - arms[1]["motionS"])
        if not math.isclose(saving, pair["opticalTimeSavedMs"], abs_tol=1e-6):
            raise ValueError("Matched-pair difference does not match MATLAB")
        pairs.append({"arms": arms, "earlierMs": saving})
    content = {
        "run": fixture["run"],
        "thresholdPercent": 100 * results["fit"]["thresholdDuty"],
        "pairs": pairs,
    }
    destination.write_bytes(
        ("window.launchEvidence = " + json.dumps(content, separators=(",", ":"), allow_nan=False) + ";\n")
        .encode("utf-8")
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    export_replay(args.study, args.destination)
