"""Score position-triggered sensor release and the resulting first passage."""

import argparse
import json
from pathlib import Path

import numpy as np

from scoreCourses import load_trace


def first_crossing(trace, target):
    # This matched campaign approaches the right straight in +Y.
    if target["section"]!="right":
        raise ValueError("The comparison expects the right-straight fixture.")
    y = trace["yM"] - target["y"]
    x = trace["xM"] - target["x"]
    elapsed = trace["elapsedS"]
    samples = np.flatnonzero((y[:-1]<=0)&(y[1:]>0)&(np.abs(x[1:])<.58))
    if not len(samples):
        return None
    i = samples[0]
    fraction = -y[i]/(y[i+1]-y[i])
    return dict(time_s=round(float(elapsed[i]+fraction*(elapsed[i+1]-elapsed[i])),3),
                offset_mm=round(1000*float(x[i]+fraction*(x[i+1]-x[i])),1))


def summarize(root):
    results = []
    for score in json.loads((root/"mission-scores.json").read_bytes()):
        case_id = score["id"]
        folder = root/"missions"/case_id
        report = json.loads((folder/"report.json").read_bytes())
        slot = report["config"]["slot"]
        target = next(p for p in report["coursePillars"] if p["id"]==slot)
        target_score = next(p for p in score["pillars"] if p["id"]==slot)
        trace = load_trace(folder/"trajectory.csv")
        commit = next((row[0] for row in report["colourCommitments"] if row[1]==slot),None)
        camera = next((row[0] for row in report["courseEvents"] if row[1]==slot and row[2] in ("RED","GREEN")),None)
        crossing = first_crossing(trace,target)
        events = {name:event or None for name,event in report["approachReveal"].items()}
        results.append(dict(
            case=case_id, recipe=report["config"]["pillarMatrix"], reveals=events,
            first_target_colour_query_s=camera, first_target_commit_s=commit, first_crossing=crossing,
            final_axle_lead_m=round(float(target["y"]-trace["yM"][-1]),4) if crossing is None else None,
            correct_target_crossings=target_score["correct"], target_min_clearance_mm=target_score["gapMm"],
            correct_course_crossings=score["correct"], expected_course_crossings=score["expected"],
            parked=score["park"], geometric_pass=score["success"], fixture_verified=report["verified"],
            contact=report["simulatedContact"] or None,
        ))
    return results


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root",type=Path)
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    args.output.write_text(json.dumps(summarize(args.root),indent=2,allow_nan=False)+"\n",encoding="utf-8")
