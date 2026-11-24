"""Measure how sightline and camera delay change the outcome on a fixed course."""

import argparse
import hashlib
import json
from pathlib import Path

from compareSightline import DIRECTORY, MINIMUM_GAP_MM, mission_score, write


def prepare(destination):
    source = DIRECTORY / "results" / "sightline-frozen-fixtures.json"
    frozen = json.loads(source.read_bytes())
    anchor = frozen["fixtures"]["late_cw"]["variants"][1]
    cases = [
        dict(anchor, id=f"boundary_{lead_mm}mm_{lag_ms}ms", cameraLagS=lag_ms / 1000,
             pillarMatrix=dict(anchor["pillarMatrix"], cameraRevealLeadM=lead_mm / 1000))
        for lead_mm in (240, 280, 320)
        for lag_ms in (90, 180)
    ]
    recipe = destination / "boundary-fixtures.json"
    if recipe.is_file() and json.loads(recipe.read_bytes()) != cases:
        raise ValueError("The saved conditions differ from the boundary grid.")
    write(recipe, cases)
    print(f"Frozen {len(cases)} cases, SHA-256 {hashlib.sha256(recipe.read_bytes()).hexdigest()}")


def summarize(destination):
    import numpy as np

    recipe = destination / "boundary-fixtures.json"
    outline = DIRECTORY.parent / "runtime/src/prod/robot_core/parking_body.json"
    body = np.array(json.loads(outline.read_bytes()))
    rows = []
    for case in json.loads(recipe.read_bytes()):
        metrics = mission_score(destination, case, "park", MINIMUM_GAP_MM, body)
        if metrics is None:
            raise FileNotFoundError(f"No native trace for {case['id']}")
        gap = min(metrics["minimum_pillar_gap_mm"], metrics["minimum_wall_gap_mm"])
        if metrics["accepted"]:
            outcome = "confirmed_pass_and_park"
        elif metrics["target_hold"] and gap >= MINIMUM_GAP_MM and not metrics["contact"]:
            outcome = "hold_without_passing"
        else:
            outcome = "failed_acceptance"
        rows.append(dict(id=case["id"], outcome=outcome,
                         reveal_lead_mm=round(1000 * case["pillarMatrix"]["cameraRevealLeadM"]),
                         camera_delay_ms=round(1000 * case["cameraLagS"]), metrics=metrics))
        print(f"{case['id']}  {outcome:24s}  min gap {gap:.1f} mm")
    write(destination / "boundary-scores.json",
          dict(fixtures_sha256=hashlib.sha256(recipe.read_bytes()).hexdigest(),
               simulated_minimum_gap_mm=MINIMUM_GAP_MM, cases=rows))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("prepare", "score"))
    parser.add_argument("destination", type=Path)
    options = parser.parse_args()
    options.destination.mkdir(parents=True, exist_ok=True)
    (prepare if options.stage == "prepare" else summarize)(options.destination)
