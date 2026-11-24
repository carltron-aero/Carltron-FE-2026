"""Test the two sightline changes independently on the three delayed courses."""

import argparse
import json
from pathlib import Path

import numpy as np

from compareSightline import DIRECTORY, mission_score, write


RECIPES = ("late_ccw", "late_cw", "late_dim_cw")


def prepare(output):
    frozen = json.loads((DIRECTORY/"results/sightline-frozen-fixtures.json").read_bytes())
    existing = json.loads((DIRECTORY/"results/sightline-paired-scores.json").read_bytes())
    lock = {}
    for name in RECIPES:
        course = frozen["fixtures"][name]["variants"][1]
        trials = [
            dict(course, id=f"{name}_motion_only", sightlineApproach=True, sightlineRegistration=False),
            dict(course, id=f"{name}_registration_only", sightlineApproach=False, sightlineRegistration=True),
        ]
        write(output/(name+".json"), trials)
        lock[name] = dict(trials=trials, prior=existing["pairs"][name])
    write(output/"ablation-fixtures.json", lock)


def summarize(output):
    lock = json.loads((output/"ablation-fixtures.json").read_bytes())
    outline = DIRECTORY.parent/"runtime/src/prod/robot_core/parking_body.json"
    body = np.array(json.loads(outline.read_bytes()))
    cases = {}
    for name, fixture in lock.items():
        result = {"reference":fixture["prior"]["reference"], "both":fixture["prior"]["candidate"]}
        for mode, scenario in zip(("motion_only", "registration_only"), fixture["trials"], strict=True):
            result[mode] = mission_score(output/name, scenario, "park", 15., body)
            if result[mode] is None:
                raise FileNotFoundError(f"The {scenario['id']} mission has no completed trace.")
        cases[name] = result
    write(output/"ablation-scores.json", cases)
    for variant in ("reference", "motion_only", "registration_only", "both"):
        print(variant, sum(case[variant]["accepted"] for case in cases.values()), "of", len(cases))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("prepare", "score"))
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    (prepare if args.stage=="prepare" else summarize)(args.output)
