"""Locate boundaries quickly using a Python port of the two native blocks."""
import argparse
import csv
import json
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import math
from pathlib import Path

from check_missions import check_case, load_trace
from mission_bridge import Mission
import numpy as np


DYNAMICS = [3., 2.4, 1., .01, .109576, .107861]
GUARD = [0, .1968, math.sqrt(2)*.025, .010, .25, 2.1]
FIELDS = ("xM","yM","headingRad","speedMps","yawRateDegS","targetMps","steering",
          "rolling","done","elapsedS","laps","commandSilence","authorized","brake",
          "phase","expired","signRetreat","knownSign","signXM","signYM","signRangeM",
          "appliedTargetMps","guardLimited","guardCapMps")


def configure(name, visibility, lag, guard, mirror=False, brake=2.4):
    dynamics = DYNAMICS.copy()
    dynamics[1] = brake
    policy = GUARD.copy()
    policy[0] = int(guard)
    return dict(id=name, direction="CLOCK" if mirror else "COUNTER",
                slot="left_60_50" if mirror else "right_60_50",
                color="RED" if mirror else "GREEN", speed=.70, silence=[0,0], dynamics=dynamics,
                guard=policy, visibilityM=visibility, cameraLagS=lag, rawRangeM=.43)


def actuator(frame, guard):
    target = frame[5]
    if not guard[0] or target<=0 or not frame[12] or frame[13] or frame[17] or frame[20]<0:
        return target, 0, -1.
    distance = max(0.,frame[20]-sum(guard[1:4]))
    q = guard[5]*guard[4]
    cap = math.sqrt(q*q+2*guard[5]*distance)-q
    return min(target,cap), int(cap<target-1e-9), cap


def plant(frame, target, dynamics):
    x,y,yaw,v,_,_,steer,rolling = frame[:8]
    acc,brake,steering,dt,r_plus,r_minus=dynamics
    rate=brake if abs(target)<abs(v) or target*v<0 else acc
    v+=max(-rate*dt,min(rate*dt,target-v))
    radius=r_plus if steer>0 else r_minus
    if rolling:
        curvature=-math.tan(steer/.8*math.atan(.104/radius))/.104
    elif abs(steer)==.8:
        curvature=-math.copysign(1/radius,steer)
    else:
        curvature=-math.tan(math.radians(40)*steer)/.104
    omega=v*curvature*steering
    change=omega*dt
    middle=yaw+change/2
    return [x+v*dt*math.cos(middle),y+v*dt*math.sin(middle),
            (yaw+change+math.pi)%(2*math.pi)-math.pi,v,math.degrees(omega)]


def run(args):
    root,destination,config=args
    mission=Mission(str(root),json.dumps(config))
    file=destination/(config["id"]+".csv")
    state=[0.]*5
    with file.open("w",encoding="utf-8",newline="") as stream:
        writer=csv.writer(stream)
        writer.writerow(FIELDS)
        for _ in range(11002):
            frame=mission.next(state)
            target,limited,cap=actuator(frame,config["guard"])
            writer.writerow([*frame,target,limited,cap])
            if frame[8]:
                break
            state=plant(frame,target,config["dynamics"])
    mission.close()
    report=json.loads(mission.summary())
    if not report:
        raise RuntimeError(f"Case did not terminate: {config['id']}")
    body=np.array(json.loads((root/"runtime/src/prod/robot_core/parking_body.json").read_text(encoding="utf-8")))
    trace = load_trace(file)
    score=check_case(report,trace,body)
    return dict(config=config, score=score, limitedTicks=int(np.sum(trace["guardLimited"])),
                firstDetectionS=report["firstDetectionS"], firstClassificationS=report["firstClassificationS"],
                firstCommitS=report["firstCommitS"], firstRawReturnS=report["firstRawReturnS"],
                error=report["error"])


def make_cases(quick):
    ranges=(.28,.33) if quick else (.24,.28,.32,.36)
    lags=(.00,.24) if quick else (.00,.12,.24,.36)
    return [configure(f"v{round(100*v):02d}-l{round(1000*l):03d}-g{g}",v,l,g)
            for v,l,g in product(ranges,lags,(0,1))]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("--workers",type=int,default=6)
    parser.add_argument("--quick",action="store_true")
    parser.add_argument("--raw-cue",action="store_true")
    args=parser.parse_args()
    root=Path(__file__).resolve().parent
    args.folder.mkdir(parents=True,exist_ok=True)
    if args.raw_cue:
        cases=[]
        for raw,missing in product((.32,.36,.43),(0,2)):
            case=configure(f"raw{round(raw*100)}-miss{missing}",.28,.24,1)
            case.update(rawRangeM=raw,missFirstRawFrames=missing)
            cases.append(case)
    else:
        cases=make_cases(args.quick)
    with ProcessPoolExecutor(args.workers) as pool:
        results=[]
        for report in pool.map(run,[(root,args.folder,c) for c in cases]):
            results.append(report)
            s=report["score"]
            print(s["id"],s["parked"],s["correctPasses"],s["signGapMm"],report["limitedTicks"],flush=True)
    (args.folder/"screening.json").write_text(json.dumps(results,indent=2)+"\n",encoding="utf-8")


if __name__=="__main__":
    main()
