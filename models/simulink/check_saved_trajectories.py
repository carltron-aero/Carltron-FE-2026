"""Recompute the Matrix verdicts from saved native trajectories and moving-car data."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np


ROOT = Path(__file__).resolve().parent
MISSION = ROOT / "full-mission"
FIELD = MISSION / "field-test"
RESULTS = FIELD / "results"
sys.path.insert(0, str(FIELD))

from compareSightline import mission_score
from verify_moving_transfer import EVIDENCE, inspect_run


def load(path):
    return json.loads(path.read_bytes())


def verify_fixture(path, scores):
    if sha256(path.read_bytes()).hexdigest() != scores["fixtures_sha256"]:
        raise ValueError(f"{path.name}: fixtures differ from the saved verdicts")
    return load(path)


def verify_case(folder, case, expectation, threshold, body, saved):
    actual = mission_score(folder, case, expectation, threshold, body)
    if actual is None:
        raise ValueError(f"{case['id']}: missing native report")
    # Round-trip tuple-valued fields so the comparison uses the same JSON types.
    actual = json.loads(json.dumps(actual))
    for key, value in saved.items():
        if actual[key] != value:
            raise ValueError(f"{case['id']}: {key} is {actual[key]!r}, expected {value!r}")
    return actual


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--save", type=Path, help="write the recomputed summary to a new file")
    args = parser.parse_args()
    body = np.array(load(MISSION / "runtime/src/prod/robot_core/parking_body.json"))
    pairs = load(RESULTS / "sightline-paired-scores.json")
    frozen = verify_fixture(RESULTS / "sightline-frozen-fixtures.json", pairs)
    fixture = frozen["fixtures"]["late_cw"]
    headline = {}
    for arm, case in zip(("reference", "candidate"), fixture["variants"], strict=True):
        headline[arm] = verify_case(RESULTS / "sightline-headline", case, fixture["expectation"],
                                    frozen["minimum_gap_mm"], body, pairs["pairs"]["late_cw"][arm])

    boundary = RESULTS / "sightline-boundary"
    saved_boundary = load(boundary / "boundary-scores.json")
    cases = verify_fixture(boundary / "boundary-fixtures.json", saved_boundary)
    saved_by_id = {row["id"]: row for row in saved_boundary["cases"]}
    boundary_results = {}
    for case in cases:
        saved = saved_by_id[case["id"]]
        stats = verify_case(boundary, case, "park", saved_boundary["simulated_minimum_gap_mm"],
                            body, saved["metrics"])
        outcome = ("hold_without_passing" if stats["target_hold"] else
                   "confirmed_pass_and_park" if stats["accepted"] else "failed")
        if outcome != saved["outcome"]:
            raise ValueError(f"{case['id']}: {outcome} differs from {saved['outcome']}")
        boundary_results[case["id"]] = dict(outcome=outcome, **stats)

    source = load(EVIDENCE / "runs.json")
    moving = {}
    for run in source["runs"]:
        correct, total, lead, complete, supported = inspect_run(run, source)
        moving[run["run"]] = dict(correct=correct, total=total, lead_mm=round(lead, 2),
                                  qualified=complete, supporting_votes=supported)
    if len(moving) != 5 or sum(row["qualified"] for row in moving.values()) != 4:
        raise ValueError("The moving-car audit no longer matches the recorded 4 of 5 verdict")
    if args.save:
        with args.save.open("x", encoding="utf-8") as file:
            file.write(json.dumps(dict(headline=headline, boundary=boundary_results, moving=moving),
                                  indent=2, allow_nan=False) + "\n")
    for arm, row in headline.items():
        print(f"{arm}: {row['correct_crossings']}/{row['total_crossings']} sides, "
              f"{row['elapsed_s']:.2f} s, {'accepted' if row['accepted'] else 'rejected'}")
    for name, row in boundary_results.items():
        print(f"{name}: {row['outcome']}")
    for name, row in moving.items():
        print(f"{name}: {row['correct']}/{row['total']} sides, "
              f"{'accepted' if row['qualified'] else 'rejected'}")


if __name__ == "__main__":
    main()
