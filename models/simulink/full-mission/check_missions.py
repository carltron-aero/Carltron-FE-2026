"""Score each native feedback trace without invoking any controller code."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np


def load_trace(path):
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    return {key: np.array([float(row[key]) for row in rows]) for key in rows[0]}


def body_at_pose(body, trace):
    yaw = trace["headingRad"][:, None]
    x, y = body.T
    return np.stack((trace["xM"][:, None]+x*np.cos(yaw)-y*np.sin(yaw),
                     trace["yM"][:, None]+x*np.sin(yaw)+y*np.cos(yaw)), axis=2)


def signed_gap(outline, lower, upper):
    """Return the euclidean polygon-to-box gap; negative means overlap."""
    box = np.array([lower, [upper[0], lower[1]], upper, [lower[0], upper[1]]])
    edge = np.roll(outline, -1, axis=1)-outline
    box_edges = np.tile([[1., 0.], [0., 1.]], (len(outline), 1, 1))
    axis = np.concatenate((np.stack((-edge[:, :, 1], edge[:, :, 0]), axis=2), box_edges), axis=1)
    axis /= np.maximum(np.linalg.norm(axis, axis=2, keepdims=True), 1e-15)
    projected_body = np.einsum('nac,npc->nap', axis, outline)
    projected_box = np.einsum('nac,pc->nap', axis, box)
    separating_gap = np.maximum(projected_body.min(axis=2)-projected_box.max(axis=2),
                                projected_box.min(axis=2)-projected_body.max(axis=2)).max(axis=1)
    vertices_to_box = np.maximum(np.maximum(outline-np.array(upper), np.array(lower)-outline), 0.)
    vertices_to_box = np.linalg.norm(vertices_to_box, axis=2).min(axis=1)
    offset = box[None, :, None, :]-outline[:, None, :, :]
    denominator = np.maximum(np.sum(edge**2, axis=2), 1e-15)
    fraction = np.clip(np.einsum('nbec,nec->nbe', offset, edge)/denominator[:, None, :], 0., 1.)
    corners_to_body = np.linalg.norm(offset-fraction[:, :, :, None]*edge[:, None, :, :],axis=3).min(axis=(1, 2))
    return np.where(separating_gap<=0, separating_gap, np.minimum(vertices_to_box, corners_to_body))


def check_case(case, trace, body):
    t, x, y = (trace[key] for key in ("elapsedS", "xM", "yM"))
    sx, sy = (trace[key][0] for key in ("signXM", "signYM"))
    outline = body_at_pose(body, trace)
    clearance = signed_gap(outline, (sx-.025, sy-.025), (sx+.025, sy+.025))
    wall_gap = np.minimum(1.5-np.abs(outline).max(axis=(1, 2)),
                          signed_gap(outline, (-.5, -.5), (.5, .5)))
    # In both mirrored fixtures the car passes northbound on the sign straight.
    cross = np.flatnonzero((y[:-1]<=sy) & (y[1:]>sy) & (np.abs(x[:-1]-sx)<.5))
    offsets = x[cross] + (sy-y[cross])/(y[cross+1]-y[cross])*(x[cross+1]-x[cross])-sx
    direction = 1 if case["config"]["color"]=="RED" else -1
    expire = trace["expired"]>0
    assert np.all((trace["brake"][expire]==1) & (trace["authorized"][expire]==0)
                  & (trace["targetMps"][expire]==0)), "Expired command still had authority"
    moving = (np.abs(trace["targetMps"])>0) & (trace["authorized"]>0)
    expiry = np.flatnonzero(expire)
    resumed = np.flatnonzero(moving & (t>t[expiry[-1]])) if len(expiry) else []
    silence_start = case["config"]["silence"][0]
    retreated = (trace["signRetreat"]>0) & (trace["targetMps"]<0)
    if case["verified"]:
        witness = case["witness"]
        assert len(cross)==3
        assert np.allclose(witness["passing_offsets_m"],offsets,atol=1e-8)
        assert abs(witness["min_sign_clearance_m"]-min(clearance))<1e-7
        assert case["parked"] and trace["phase"][-1]==6 and min(clearance)>0
    if case["parked"]:
        assert trace["done"][-1] == 1 and abs(trace["speedMps"][-1])<=.02
    return dict(id=case["config"]["id"], parked=case["parked"], elapsedS=float(t[-1]),
                verified=case["verified"],
                passOffsetsMm=list(np.round(offsets*1000,3)), correctPasses=int(np.count_nonzero(offsets*direction>0)),
                signGapMm=round(min(clearance)*1000,3), wallGapMm=round(min(wall_gap)*1000,3),
                finalSpeedMps=float(trace["speedMps"][-1]), retreatTicks=int(np.count_nonzero(retreated)),
                expiryTicks=len(expiry),
                expiryAfterInjectionMs=round((t[expiry[0]]-silence_start)*1000,4) if len(expiry) else None,
                resumeAfterInjectionMs=round((t[resumed[0]]-silence_start)*1000,4) if len(resumed) else None)


def main(root, results):
    reports = json.loads((results / "mission-results.json").read_text(encoding="utf-8"))
    body = np.array(json.loads((root / "runtime/src/prod/robot_core/parking_body.json").read_text(encoding="utf-8")))
    scores = [check_case(case,load_trace(results/case["config"]["id"]/"trajectory.csv"),body)
              for case in reports]
    compare = json.loads((root / "original-plant-score.json").read_text(encoding="utf-8"))
    expected = compare["witness"]["passing_offsets_m"]
    nominal = reports[0]["witness"]["passing_offsets_m"]
    assert np.allclose(nominal,expected,atol=1e-8), "Legacy/Simulink plant parity failed on sign crossing"
    result = dict(legacyPlantCrossingParity=True, archivedHarnessSha256=compare["harness_sha256"],
                  cases=scores)
    (results/"independent-score.json").write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(result,indent=2))


if __name__ == "__main__":
    arguments = argparse.ArgumentParser(description=__doc__)
    arguments.add_argument("results", type=Path)
    main(Path(__file__).resolve().parent, arguments.parse_args().results)
