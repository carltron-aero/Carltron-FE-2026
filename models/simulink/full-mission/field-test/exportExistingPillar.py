"""Export the first-passage comparison from the native Simulink traces."""

import argparse
import json
from pathlib import Path

from scoreCourses import load_trace


def export(folder, destination):
    missions = {item["id"]:item for item in json.loads((folder/"mission-scores.json").read_bytes())}
    report = []
    traces = {}
    for name,score in missions.items():
        run = folder/"missions"/name
        evidence = json.loads((run/"report.json").read_bytes())
        case = evidence["config"]
        slot = case["slot"]
        target = next(p for p in evidence["coursePillars"] if p["id"]==slot)
        crossing = next(p for p in score["pillars"] if p["id"]==slot)
        detection = evidence["firstDetectionS"]
        commitment = evidence["firstCommitS"]
        report.append(dict(case=name, scene_colour=target["color"], camera_colour=case["pillarMatrix"]["cameraColour"],
                           camera_onset_s=case["pillarMatrix"]["cameraOnsetS"],
                           first_detection_s=round(detection,3) if isinstance(detection,(int,float)) else None,
                           first_commitment_s=round(commitment,3) if isinstance(commitment,(int,float)) else None,
                           target_correct_crossings=crossing["correct"],
                           course_correct_crossings=score["correct"], course_expected_crossings=score["expected"],
                           parked=score["park"], controller_fixture_verified=evidence["verified"],
                           target_crossing_offsets_mm=crossing["offsetMm"]))
        trace = load_trace(run/"trajectory.csv")
        mask = (trace["elapsedS"]<12)&(trace["yM"]>=-.65)&(trace["yM"]<=.44)&(trace["xM"]>=.62)
        traces[name] = zip(trace["yM"][mask],trace["xM"][mask],strict=True)
    (destination/"existing-pillar-scores.json").write_text(
        json.dumps(report,indent=2,allow_nan=False)+"\n",encoding="utf-8")

    def x(along):
        return 92+(along+.65)*500

    def y(lateral):
        return 388-(lateral-.62)*500

    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="704" height="449" viewBox="0 0 704 449" role="img">',
           '<title>First simulated passage past the same fixed red pillar</title>',
           '<rect width="704" height="449" fill="white"/>',
           '<g font-family="Arial, sans-serif" font-size="14" fill="#1b3442">',
           '<text x="42" y="30" font-size="23">First passage past the same red pillar</text>']
    for tick in (-.6,-.4,-.2,0,.2,.4):
        pos = x(tick)
        svg += [f'<path d="M{pos} 78 V388" stroke="#d9e4ea"/>',
                f'<text x="{pos}" y="410" text-anchor="middle">{tick:g}</text>']
    for tick in (.65,.8,.95,1.1,1.23):
        pos = y(tick)
        svg += [f'<path d="M92 {pos} H637" stroke="#d9e4ea"/>',
                f'<text x="80" y="{pos+4}" text-anchor="end">{tick:g}</text>']
    svg += ['<path d="M92 78 V388 H637" fill="none" stroke="#8198a5"/>',
            '<text x="364" y="438" text-anchor="middle">Along-track position relative to pillar (m)</text>',
            '<text x="24" y="233" text-anchor="middle" transform="rotate(-90 24 233)">Field X (m)</text>']
    for case,colour,label,legend in (
            ("existing_red","#08708a","Camera reports red",98),
            ("existing_green_view","#52732c","Camera reports green",286)):
        points = " ".join(f"{x(a):.2f},{y(b):.2f}" for a,b in traces[case])
        svg += [f'<polyline points="{points}" stroke="{colour}" stroke-width="3.3" fill="none"/>',
                f'<path d="M{legend} 54 h24" stroke="{colour}" stroke-width="3.3"/>',
                f'<text x="{legend+31}" y="59">{label}</text>']
    svg += [f'<rect x="{x(-.025):.1f}" y="{y(.925):.1f}" width="{x(.025)-x(-.025):.1f}" '
            f'height="{y(.875)-y(.925):.1f}" rx="2" fill="#ba4149"/>',
            f'<text x="{x(.038):.1f}" y="{y(.9)+5:.1f}">Fixed red pillar</text>', '</g></svg>']
    (destination/"existing-pillar-crossings.svg").write_text("\n".join(svg)+"\n",encoding="utf-8")


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("destination",type=Path)
    args = parser.parse_args()
    export(args.folder,args.destination)
