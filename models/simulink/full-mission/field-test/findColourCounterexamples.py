"""Find and reduce unsupported camera commitments in saved closed-loop missions."""

import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np

from compareSightline import DIRECTORY, write

sys.path.insert(0, str(DIRECTORY/"camera"))
from pillar_profile import PillarProfile
from registered_colour import lower_face_colour
from ring_observer import RingObserver
from virtual_field import VirtualField


def snapshot(path, stamp):
    with (path/"trajectory.csv").open(newline="") as trace, (path/"sensors-at-steering.csv").open(newline="") as observed:
        for state, measurement in zip(csv.DictReader(trace), csv.DictReader(observed), strict=True):
            if abs(float(state["elapsedS"])-stamp)<.001:
                pose = [float(state[k]) for k in ("xM","yM","headingRad")]
                estimate = [float(measurement[k]) for k in ("estimatedX","estimatedY","estimatedYaw")]
                return pose,estimate
    raise ValueError(f"{path.name} has no pose at {stamp} s.")


def reduce_scene(scene, agrees):
    retained = list(scene)
    while True:
        for index in range(len(retained)):
            subset = retained[:index]+retained[index+1:]
            if agrees(subset):
                retained = subset
                break
        else:
            return retained


def find_in_case(path, field, reader):
    report = json.loads((path/"report.json").read_bytes())
    config = report["config"]
    target = next(p for p in report["coursePillars"] if p["id"]==config["slot"])
    variant = config["pillarMatrix"]
    profile = PillarProfile(**variant["profile"])
    reveal = report["approachReveal"]["camera"]
    enabled = max(reveal["time_s"],variant["cameraOnsetS"]) if reveal else math.inf
    commits = [(t,label) for t,sid,label in report["colourCommitments"] if sid==target["id"] and t<enabled-.001]
    if not commits:
        return []
    commit,committed = commits[0]
    options = [t for t,sid,label,*_ in report["colourQueries"]
               if sid==target["id"] and label==committed and commit-.8<=t+config["cameraLagS"]<=commit+.001]
    witnesses = []
    for stamp in options[-3:]:
        pose, estimate = snapshot(path,stamp)
        dx,dy = (target[k]-estimate[i] for i,k in enumerate(("x","y")))
        c,s = math.cos(estimate[2]),math.sin(estimate[2])
        local = np.array([c*dx+s*dy,-s*dx+c*dy])
        scene = [pillar for pillar in report["coursePillars"] if pillar["id"]!=target["id"]]

        def render(pillars):
            return field.mission_frame(pose,[target,*pillars],config,stamp,profile=profile,camera_revealed=False)

        def classify(pillars):
            return reader.classify(render(pillars),local-[.0975,0.])[0]

        full = classify(scene)
        if full!=committed:
            witnesses.append(dict(time_s=stamp,committed=committed,reproduced=False,replay=full))
            continue
        minimal = reduce_scene(scene,lambda pillars:classify(pillars)==committed)
        registered = lower_face_colour(render(minimal),field.lens,local-[field.forward,0.],-estimate[2])
        without = {p["id"]:classify([other for other in minimal if other is not p]) for p in minimal}
        witnesses.append(dict(time_s=stamp,committed=committed,reproduced=True,replay=full,
                              first_commitment_s=commit,target_enable_s=enabled if math.isfinite(enabled) else None,
                              nominated_target=target["id"],nominated_target_colour=target["color"],
                              retained_pillars=[dict(id=p["id"],colour=p["color"]) for p in minimal],
                              camera_with_each_retained_pillar_removed=without,
                              registered_camera_vote=registered))
    return witnesses


def search(project, output):
    evidence = project/"evidence"
    data = json.loads((evidence/"trace-index.json").read_bytes())
    lens = json.loads((DIRECTORY/"camera/lens.json").read_bytes())
    field, reader = VirtualField(lens), RingObserver()
    failures = {}
    for run in data:
        if run["accepted"]:
            continue
        examples = find_in_case(evidence/run["folder"],field,reader)
        if examples:
            failures[run["id"]] = examples
    reconstructed = [frame for rows in failures.values() for frame in rows if frame["reproduced"]]
    summary = dict(missions=len(data),suspect_missions=len(failures),reconstructed_frames=len(reconstructed),
                   singleton_frames=sum(len(row["retained_pillars"])==1 for row in reconstructed),
                   rejected_by_registration=sum(row["registered_camera_vote"]!=row["committed"] for row in reconstructed))
    write(output,dict(summary=summary,cases=failures))
    print(json.dumps(summary))


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("project",type=Path)
    parser.add_argument("output",type=Path)
    args = parser.parse_args()
    search(args.project,args.output)
