"""Independently score native forecast endpoints against recorded camera poses."""
import csv
import json
from collections import defaultdict
from pathlib import Path
from statistics import median
import sys

import numpy as np


def rows(path):
    with path.open(encoding="utf-8",newline="") as handle:
        return list(csv.DictReader(handle))


def body(pose,outline):
    x,y,yaw=pose
    c,s=np.cos(yaw),np.sin(yaw)
    return outline@np.array([[c,s],[-s,c]])+[x,y]


def check(folder):
    study=Path(__file__).resolve().parent
    meta=json.loads((study/"recordings.json").read_bytes())
    outline=np.array(json.loads((study.parent/"runtime/src/prod/robot_core/parking_body.json").read_bytes()))
    cameras={r["id"]:np.loadtxt(study/(r["id"]+"-camera.csv"),delimiter=",",skiprows=1) for r in meta}
    roles={r["id"]:r["role"] for r in meta}
    previous={}; groups=defaultdict(list)
    forecasts=rows(folder/"forecasts.csv")
    for row in forecasts:
        run,shift,horizon,phase=row["run"],int(row["shiftMs"]),float(row["horizonS"]),int(row["phase"])
        start,end=int(row["startIndex"])-1,int(row["endIndex"])-1
        a,b=cameras[run][[start,end]]
        assert roles[run]==row["role"] and int(row["startFrame"])==a[4] and int(row["endFrame"])==b[4]
        assert abs(b[0]-a[0]-horizon)<=.0360001 and a[5]==b[5]
        key=run,shift,horizon
        assert a[0]>=previous.get(key,-1)-1e-8
        previous[key]=b[0]
        assert max(abs(b[1:4]-[float(row["real"+k]) for k in ("X","Y","Yaw")]))<1e-7
        errors=[]
        for mode in ("nom","fit"):
            pose=[float(row[mode+k]) for k in ("X","Y","Yaw")]
            err=1000*np.max(np.linalg.norm(body(pose,outline)-body(b[1:4],outline),axis=1))
            assert abs(err-float(row[mode+"BodyMm"]))<1e-6
            errors.append(float(err))
        groups[run,shift,horizon,phase].append(errors)
    results=[]
    for shift in (-10,0,10):
        for h in (.25,.5,1):
            for phase in (1,2,3):
                values=[np.median(q,axis=0) for (r,s,hs,ph),q in groups.items()
                        if roles[r]=="evaluation" and (s,hs,ph)==(shift,h,phase)]
                if not values:
                    continue
                a,b=zip(*values)
                n=sum(len(q) for (r,s,hs,ph),q in groups.items()
                      if roles[r]=="evaluation" and (s,hs,ph)==(shift,h,phase))
                results.append(dict(shiftMs=shift,horizonS=h,phase=phase,windows=n,runs=len(a),
                                    improved=sum(int(y<x) for x,y in values),
                                    baselineRunMedianMm=round(median(a),3),responseRunMedianMm=round(median(b),3)))
    report=dict(forecasts=len(forecasts),fitRuns=[r for r in roles if roles[r]=="fit"],
                evaluationRuns=[r for r in roles if roles[r]=="evaluation"],results=results)
    print(json.dumps(report,indent=2))


if __name__=="__main__":
    check(Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).resolve().parent/"results")
