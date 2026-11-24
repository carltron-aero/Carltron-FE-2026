"""Publish synchronized camera, LiDAR, vehicle and decision traces from native mission outputs."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image

from scoreCourses import score, load_trace

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT/"camera"))
from sensor_course import SensorCourse
from optics import project


def compact_json(data):
    return json.dumps(data,separators=(",",":"),allow_nan=False)


def export(case, trace, body, lens, media):
    config=case["config"]
    t=trace["elapsedS"]
    result=score(case,trace,body)
    sensors=np.array(case["sensorTrace"])
    true=np.column_stack([np.interp(sensors[:,0],t,trace[k]) for k in ("xM","yM")])
    error=np.linalg.norm(true-sensors[:,1:3],axis=1)*1000
    uncorrected=np.linalg.norm(true-sensors[:,4:6],axis=1)*1000
    phase=trace["phase"].copy()
    phase[(phase==0)&(trace["laps"]>0)]=1
    # The archived harness labels idle navigation as phase 0. Mark departure
    # until the first applied forward-navigation command.
    forward=np.flatnonzero(trace["fieldResponseActive"]>0)
    if forward.size: phase[forward[0]:][phase[forward[0]:]==0]=1
    track=np.column_stack([trace[k] for k in ("elapsedS","xM","yM","headingRad","speedMps","appliedTargetMps","steering",
                                             "laps","brake","signRetreat","guardLimited")]+[phase])
    steps=np.unique(np.r_[np.arange(0,len(track),10), len(track)-1])
    course=SensorCourse(config,lens)
    world=course.field
    reveal=(case.get("approachReveal") or {}).get("camera") or {}
    camera_reveal_time=reveal.get("time_s")
    stride=10 if config["id"].startswith("mission-") else 25
    camera_steps=np.unique(np.r_[np.arange(0,len(track),stride),len(track)-1])
    width=220
    sheet_frames=64
    camera_targets=[]
    queries=case["colourQueries"]
    query_times=[q[0] for q in queries]
    slot_by_id={p["id"]:p for p in case["coursePillars"]}
    for begin in range(0,len(camera_steps),sheet_frames):
        block=camera_steps[begin:begin+sheet_frames]
        sheet=Image.new("RGB",(width*8,width*((len(block)+7)//8)))
        for j,k in enumerate(block):
            sample=track[k]
            camera_revealed = (course.camera_reveal.lead_m is None
                               or camera_reveal_time is not None and sample[0]>=camera_reveal_time)
            rgb=world.mission_frame(sample[1:4],case["coursePillars"],config,sample[0],
                                    profile=course.range.pillar_profile,camera_revealed=camera_revealed)
            tile=Image.fromarray(rgb).resize((width,width),Image.Resampling.BILINEAR)
            sheet.paste(tile,((j%8)*width,(j//8)*width))
            query_index=np.searchsorted(query_times,sample[0]+1e-6,side="right")-1
            target=None
            if query_index>=0:
                tm,sid,*_=queries[query_index]
                if sample[0]-tm<.20 and sid in slot_by_id:
                    xy,_,vis=world.centres(sample[1:4],[slot_by_id[sid]])
                    if vis[0]:
                        point=project(np.array([[*xy[0],.05-lens["fixed_height_m"]]]),lens["parameters"],lens["model"])[0]
                        if np.all((point>=0)&(point<=1099)):target=(point/5).round(1).tolist()
            camera_targets.append(target)
        sheet.save(media/(config["id"]+"-"+str(begin//sheet_frames)+".webp"),quality=82)
    commits=case["colourCommitments"]
    crossing=[]
    tangents={"right":(0,1),"top":(-1,0),"left":(0,-1),"bottom":(1,0)}
    for pillar in case["coursePillars"]:
        tangent=np.array(tangents[pillar["section"]])*(1 if config["direction"]=="COUNTER" else -1)
        positions=track[:,1:3]-[pillar["x"],pillar["y"]]
        projection=positions@tangent
        steps_cross=np.flatnonzero((projection[:-1]<=0)&(projection[1:]>0))
        for j in steps_cross:
            frac=-projection[j]/(projection[j+1]-projection[j])
            offset=(positions[j]+frac*(positions[j+1]-positions[j]))@[tangent[1],-tangent[0]]
            if abs(offset)<.58:
                good=offset*(1 if pillar["color"]=="RED" else -1)>0
                crossing.append([round(t[j]+frac*(t[j+1]-t[j]),3),pillar["id"],bool(good),round(offset*1000,1)])
    crossing.sort()
    assert len(crossing)==sum(len(p["offsetMm"]) for p in result["pillars"])
    active=next((list(item) for item in case["colourQueries"]),None)
    result.update(elapsedS=round(float(t[-1]),2),scanCounts=case["scanCounts"],
                  odometryP95mm=round(float(np.percentile(uncorrected,95)),1),
                  correctedP95mm=round(float(np.percentile(error,95)),1),
                  firstQueryS=active[0] if active else None,fallbacks=case["emptyFallbacksRejected"],
                  contact=case.get("simulatedContact") or None,
                  depthRangeUses=case.get("depthRangeUses",0),cappedTicks=case.get("cappedTicks",0))
    if case.get("scanTimingSummary"):
        result["scanTiming"] = case["scanTimingSummary"]
    config = {key: value for key, value in config.items() if key != "scanTiming"}
    return dict(config=config,score=result,layout=case["coursePillars"],route=track[steps].round(5).tolist(),
                cameraTimes=t[camera_steps].round(4).tolist(),cameraTargets=camera_targets,
                scans=case["rangeDisplay"],queries=case["colourQueries"],
                localisation=sensors.round(5).tolist(),commits=commits,crossings=crossing,
                depthImages=case.get("depthImages",[]),depthObservations=case.get("depthObservations",[]))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    p.add_argument("missions",type=Path,nargs="+")
    args=p.parse_args()
    media=args.output/"media"
    media.mkdir(parents=True,exist_ok=True)
    lens=json.loads((ROOT/"camera/lens.json").read_bytes())
    body=np.array(json.loads((ROOT.parent/"runtime/src/prod/robot_core/parking_body.json").read_bytes()))
    sources={}
    for group in args.missions:
        for path in sorted(group.glob("*/report.json")):
            sources[path.parent.name]=path
    runs=[]
    for name,path in sources.items():
        case=json.loads(path.read_bytes())
        trace=load_trace(path.with_name("trajectory.csv"))
        run_path=media/(name+".json")
        source_mtime=max(path.stat().st_mtime,Path(__file__).stat().st_mtime,
                         (ROOT/"camera/virtual_field.py").stat().st_mtime)
        if run_path.is_file() and run_path.stat().st_mtime>=source_mtime:
            run=json.loads(run_path.read_bytes())
        else:
            run=export(case,trace,body,lens,media)
            run_path.write_text(compact_json(run),encoding="utf-8")
        runs.append(run)
        r=run["score"]
        print(r["id"], r["success"], r["correct"], r["expected"], r["park"],r["correctedP95mm"], flush=True)
    (args.output/"missions.js").write_text("window.MISSION_RUNS="+compact_json(runs)+";\n",encoding="utf-8")
    (args.output/"sensor-scores.json").write_text(json.dumps([r["score"] for r in runs],indent=2)+"\n",encoding="utf-8")


if __name__=="__main__":
    main()
