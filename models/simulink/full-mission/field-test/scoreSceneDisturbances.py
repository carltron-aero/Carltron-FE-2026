"""Compare recorded observations and closed-loop localisation on matched scenes."""

import argparse
import json
from pathlib import Path

import numpy as np

from scoreCourses import load_trace


def summarize(folder):
    replay = json.loads((folder/"disturbance-replay-results.json").read_bytes())["results"]
    missions = json.loads((folder/"mission-scores.json").read_bytes())
    rows = []
    for score in missions:
        case_id = score["id"]
        path = folder/"missions"/case_id
        report = json.loads((path/"report.json").read_bytes())
        sensors = load_trace(path/"sensors-at-steering.csv")
        pose = load_trace(path/"trajectory.csv")
        np.testing.assert_allclose(sensors["elapsedS"],pose["elapsedS"],rtol=0,atol=1e-7)
        samples = ((pose["speedMps"]>.05) & (pose["xM"]>.65) & (np.abs(pose["yM"])<.65)
                   & (np.abs(pose["headingRad"]-np.pi/2)<np.radians(25))
                   & (sensors["acceptedWallFits"]>0))
        x_error = (sensors["estimatedX"]-pose["xM"])[samples]*1000
        y_error = (sensors["estimatedY"]-pose["yM"])[samples]*1000
        tape = replay[case_id]
        target = next(p for p in score["pillars"] if p["id"]==report["config"]["slot"])
        disturbed = report.get("disturbedScans",[])
        rows.append(dict(
            id=case_id, recipe=report["config"]["pillarMatrix"], simulated_body_crossings=score["correct"],
            expected_crossings=score["expected"], parked=score["park"], target_clearance_mm=target["gapMm"],
            geometry_success=score["success"], simulated_contact=report["simulatedContact"] or None,
            controller_fixture_verified=report["verified"], first_commitment_s=report["firstCommitS"] or None,
            right_straight_pose_samples=int(samples.sum()),
            right_straight_median_x_error_mm=round(float(np.median(x_error)),2) if len(x_error) else None,
            right_straight_error_p95_mm=round(float(np.percentile(np.hypot(x_error,y_error),95)),2)
            if len(x_error) else None,
            replay_pillar_hits=sum(event["detected"] for event in tape["events"]),
            replay_max_injected_beams=max(event["changed_beams"] for event in tape["events"]),
            replay_decision=tape["route_decision"],
            simulated_modified_scans=sum(total>0 for _,_,total in disturbed),
            simulated_shifted_wall_scans=sum(wall>0 for _,wall,_ in disturbed),
        ))
    return dict(localisation_region="Right straight, |Y|<0.65 m, X>0.65 m, heading 90° ±25°, speed>0.05 m/s",
                provenance="Known simulated chassis pose versus scheduled estimator output",
                cases=rows)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("output",type=Path)
    args = parser.parse_args()
    results = summarize(args.folder)
    args.output.write_text(json.dumps(results,indent=2,allow_nan=False)+"\n",encoding="utf-8")
