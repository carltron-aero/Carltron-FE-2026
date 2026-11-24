"""Score each pillar crossing, contact and parked outline from native Simulink traces."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import sys
import numpy as np

STUDY=Path(__file__).resolve().parent
sys.path.insert(0,str(STUDY.parent))
from check_missions import body_at_pose, load_trace, signed_gap


def minimum_gap(outline, lo, hi):
    # AABB distance is a lower bound; once it exceeds the best true gap no
    # remaining disjoint box can improve that gap. Always inspect overlaps.
    lo,hi=np.array(lo),np.array(hi)
    d=np.maximum(0.,np.maximum(lo-outline.max(axis=1),outline.min(axis=1)-hi))
    lower=np.linalg.norm(d,axis=1); order=np.argsort(lower); best=float("inf")
    for start in range(0,len(order),192):
        ix=order[start:start+192]
        if lower[ix[0]]>max(best,0):break
        best=min(best,float(np.min(signed_gap(outline[ix],lo,hi))))
    return best


def score(case, trace, body):
    cfg=case["config"]; xy=np.column_stack((trace["xM"],trace["yM"]))
    outline=body_at_pose(body,trace)
    outer=1.5-float(np.max(np.abs(outline)))
    wall=min(outer,minimum_gap(outline,[-.5,-.5],[.5,.5]))
    bay_gap=min(minimum_gap(outline,[.135,-1.5],[.155,-1.3]),
                minimum_gap(outline,[.50,-1.5],[.52,-1.3]))
    final=outline[-1]; bay_margin=min(final[:,0].min()-.155,.50-final[:,0].max(),
                              final[:,1].min()+1.5,-1.3-final[:,1].max())
    park=bool(bay_margin>=0 and abs(trace["speedMps"][-1])<=.02 and
              trace["laps"][-1]>=3 and trace["phase"][-1]>=5 and trace["done"][-1])
    scored=[]; course_gap=float("inf")
    forward={"right":(0,1),"top":(-1,0),"left":(0,-1),"bottom":(1,0)}
    for p in case["coursePillars"]:
        centre=np.array([p["x"],p["y"]])
        tangent=np.array(forward[p["section"]])*(1 if cfg["direction"]=="COUNTER" else -1)
        right=np.array([tangent[1],-tangent[0]])
        along=(xy-centre)@tangent; offset=(xy-centre)@right
        ix=np.flatnonzero((along[:-1]<=0)&(along[1:]>0))
        at=offset[ix]-(along[ix]/(along[ix+1]-along[ix]))*(offset[ix+1]-offset[ix])
        at=at[np.abs(at)<.58]
        half=np.array([p.get("width_m",.05),p.get("depth_m",.05)])/2
        gap=minimum_gap(outline,centre-half,centre+half)
        course_gap=min(course_gap,gap)
        ok=int(np.count_nonzero(at*(1 if p["color"]=="RED" else -1)>0))
        scored.append(dict(id=p["id"],color=p["color"],correct=ok,offsetMm=(at*1000).round(2).tolist(),
                           gapMm=round(gap*1000,2)))
    obs=case["courseEvents"]; labels={p["id"]:p["color"] for p in case["coursePillars"]}
    votes=Counter("other" if e[2]=="OTHER" else "correct" if e[2]==labels[e[1]] else "wrong" for e in obs)
    expected=3*len(scored); correct=sum(s["correct"] for s in scored)
    success=bool(park and min(course_gap,wall,bay_gap)>0 and all(s["correct"]==len(s["offsetMm"])==3 for s in scored))
    return dict(id=cfg["id"],expected=expected,correct=correct,park=park,gap=round(course_gap*1000,2),
                wall=round(wall*1000,2),bayWall=round(bay_gap*1000,2),bayMargin=round(float(bay_margin)*1000,2),
                success=success,votes=dict(votes),pillars=scored,
                fixtureVerified=case["verified"],fixtureMessage=(case["error"] or "").split("\n")[0])


def main():
    args=argparse.ArgumentParser();args.add_argument("directory",type=Path);args.add_argument("output",type=Path)
    opt=args.parse_args()
    body=np.array(json.loads((STUDY.parent/"runtime/src/prod/robot_core/parking_body.json").read_bytes()))
    results=[]
    for case in json.loads((opt.directory/"mission-results.json").read_bytes()):
        trace=load_trace(opt.directory/case["config"]["id"]/"trajectory.csv")
        results.append(score(case,trace,body))
    opt.output.write_text(json.dumps(results,indent=2)+"\n")
    print(f"{sum(s['success'] for s in results)} of {len(results)} complete across all scored conditions")


if __name__=="__main__":
    main()
