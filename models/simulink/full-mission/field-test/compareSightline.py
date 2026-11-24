"""Prepare and score fixed, paired tests of the experimental sightline policy."""

import argparse
import hashlib
import json
from pathlib import Path

from scoreCourses import load_trace, score


DIRECTORY = Path(__file__).resolve().parent
MINIMUM_GAP_MM = 15.


def write(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def prepare(destination):
    # None of these runs is the 300 mm development mission.
    recipes = [
        ("nominal", "COUNTER", "GREEN", .53, .53, .08, .65, .88, "park"),
        ("late_ccw", "COUNTER", "RED", .56, .32, .12, .67, .83, "park"),
        ("late_cw", "CLOCK", "GREEN", .55, .31, .09, .65, .82, "park"),
        ("late_dim_cw", "CLOCK", "RED", .53, .325, .14, .68, .72, "park"),
        ("outside_reserve", "COUNTER", "RED", .55, .19, .10, .66, .85, "hold"),
        ("no_colour", "CLOCK", "RED", .54, .32, .08, .69, .84, "hold"),
    ]
    reference = json.loads((DIRECTORY/"sensor-comparison.json").read_bytes())[0]
    fixtures = {}
    for index, (name, direction, colour, lidar, camera, lag, speed, light, expectation) in enumerate(recipes):
        first, opposite = ("right", "left") if direction == "COUNTER" else ("left", "right")
        slot = f"{first}_60_50"
        pillars = [
            dict(id=slot, color=colour),
            dict(id=f"top_40_{0 if index % 2 else 100}", color="GREEN"),
            dict(id=f"top_60_{100 if index % 2 else 0}", color="RED"),
            dict(id=f"{opposite}_60_50", color="GREEN"),
        ]
        scenario = dict(reference, direction=direction, slot=slot, color=colour, speed=speed,
                        seed=26112464 + index, light=light, cameraLagS=lag,
                        lidarLatencyS=.04 + .01 * (index % 3), pillars=pillars,
                        stopAtContact=True, requireColourEvidence=True,
                        # Score against the drawn layout rather than the
                        # archived northbound single-pillar witness.
                        layoutDraw={"family":"sightline_confirmation", "case":name},
                        pillarMatrix=dict(profile={"seed":26112464 + index},
                                          lidarRevealLeadM=lidar, cameraRevealLeadM=camera,
                                          lidarOnsetS=0., cameraOnsetS=120. if name=="no_colour" else 0.))
        fixtures[name] = dict(expectation=expectation, variants=[
            dict(scenario, id=f"{name}_reference"),
            dict(scenario, id=f"{name}_candidate", sightlineCandidate=True),
        ])
    lock = destination/"frozen-fixtures.json"
    frozen = dict(minimum_gap_mm=MINIMUM_GAP_MM, fixtures=fixtures)
    if lock.exists():
        if json.loads(lock.read_bytes()) != frozen:
            raise RuntimeError("The saved validation fixtures differ.")
    else:
        write(lock, frozen)
    for name, fixture in fixtures.items():
        write(destination/(name+".json"), fixture["variants"])
    print(f"Frozen {len(fixtures)} pairs. SHA-256 {hashlib.sha256(lock.read_bytes()).hexdigest()}")


def mission_score(directory, scenario, expectation, threshold, body):
    entry = directory/scenario["id"]
    if not (entry/"report.json").is_file():
        return None
    report = json.loads((entry/"report.json").read_bytes())
    if report["config"] != scenario:
        raise ValueError(f"Case settings differ from the frozen fixture for {scenario['id']}")
    trace = load_trace(entry/"trajectory.csv")
    geometry = score(report, trace, body)
    target = next(p for p in geometry["pillars"] if p["id"] == scenario["slot"])
    gaps = [geometry[key] for key in ("gap", "wall", "bayWall")]
    safe = min(gaps) >= threshold and not report.get("simulatedContact")
    committed = [(time, colour) for time, slot, colour in report.get("colourCommitments", ())
                 if slot==scenario["slot"]]
    reveal = report.get("approachReveal", {}).get("camera")
    first_valid_reveal = max(reveal["time_s"], scenario["pillarMatrix"]["cameraOnsetS"]) if reveal else None
    first_available_vote = next((
        time + scenario["cameraLagS"] for time, slot, colour, *_ in report.get("colourQueries", ())
        if slot == scenario["slot"] and colour == scenario["color"]
        and first_valid_reveal is not None and time + .001 >= first_valid_reveal
    ), None)
    unsupported_commitment = any(
        first_available_vote is None or time + .001 < first_available_vote or colour != scenario["color"]
        for time, colour in committed
    )
    stopped = abs(trace["speedMps"][-1]) <= .02 and abs(trace["appliedTargetMps"][-2]) <= .02
    correct_hold = bool(stopped and not target["offsetMm"] and not committed and not geometry["park"])
    outcome = geometry["success"] and bool(committed) if expectation=="park" else correct_hold
    checks = [status["cap_mps"] for _, status in report.get("sightlineApproachChecks", ())]
    rejected = [(time, slot) for time, slot, ring, registered in report.get("colourRegistrationChecks", ())
                if ring != registered]
    return dict(accepted=bool(safe and outcome and not unsupported_commitment), parked=geometry["park"],
                correct_crossings=geometry["correct"], total_crossings=geometry["expected"],
                minimum_pillar_gap_mm=geometry["gap"], target_gap_mm=target["gapMm"],
                minimum_wall_gap_mm=round(min(gaps[1:]), 2),
                target_crossings=len(target["offsetMm"]), target_commitments=committed,
                first_delivered_visible_vote_s=round(first_available_vote, 3) if first_available_vote is not None else None,
                unsupported_commitment=unsupported_commitment, pre_reveal_registration_vetoes=sum(
                    slot == scenario["slot"] and (first_valid_reveal is None or time < first_valid_reveal)
                    for time, slot in rejected),
                contact=report.get("simulatedContact"), final_speed_mps=float(trace["speedMps"][-1]),
                watchdog_ticks=report["expiredTicks"], elapsed_s=round(report["elapsedS"], 2),
                revealed=report.get("approachReveal", {}), creep_requests=len(checks),
                lowest_candidate_cap_mps=round(min(checks), 3) if checks else None,
                target_hold=correct_hold)


def summarize(directory):
    import numpy as np

    lock = directory/"frozen-fixtures.json"
    frozen = json.loads(lock.read_bytes())
    outline = DIRECTORY.parent/"runtime/src/prod/robot_core/parking_body.json"
    body = np.array(json.loads(outline.read_bytes()))
    rows = {}
    for name, fixture in frozen["fixtures"].items():
        expectation = fixture["expectation"]
        rows[name] = {
            "expectation": expectation,
            **{label:mission_score(directory/name, scenario, expectation, frozen["minimum_gap_mm"], body)
               for label, scenario in zip(("reference", "candidate"), fixture["variants"], strict=True)},
        }
    result = dict(fixtures_sha256=hashlib.sha256(lock.read_bytes()).hexdigest(), pairs=rows)
    write(directory/"paired-scores.json", result)
    for name, row in rows.items():
        print(name, *("pending" if row[label] is None else "pass" if row[label]["accepted"] else "fail"
                     for label in ("reference", "candidate")))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("prepare", "score"))
    parser.add_argument("destination", type=Path)
    options = parser.parse_args()
    options.destination.mkdir(parents=True, exist_ok=True)
    (prepare if options.stage=="prepare" else summarize)(options.destination)
