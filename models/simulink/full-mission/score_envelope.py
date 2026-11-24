"""Score crossing, feasibility, and independent timing in native cases."""
import argparse
import json
import math
from pathlib import Path
import numpy as np

from check_missions import body_at_pose, check_case, load_trace, signed_gap


def at_or_after(trace, name, time):
    if time is None or time==[]:
        return None
    index=int(np.searchsorted(trace["elapsedS"],time-1e-6))
    return float(trace[name][index])


def classify(score):
    if score["signGapMm"]<=0 or score["wallGapMm"]<=0:
        return "contact"
    if len(score["passOffsetsMm"])!=score["correctPasses"]:
        return "wrong side"
    if score["verified"] and score["parked"] and score["correctPasses"]==3:
        return "completed"
    if abs(score["finalSpeedMps"])<.001:
        return "held"
    return "incomplete"


def score_report(report, directory, body):
    config=report["config"]
    trace=load_trace(directory/config["id"]/"trajectory.csv")
    score=check_case(report,trace,body)
    speed=trace["appliedTargetMps"]
    original=trace["targetMps"]
    limited=trace["guardLimited"]!=0
    denials=(trace["authorized"]==0) | (trace["brake"]>0) | (original<=0)
    assert np.array_equal(speed[denials],original[denials]),"Reserve changed a denied or non-forward command"
    assert np.array_equal(limited,np.abs(speed-original)>1e-9)
    assert np.all(speed[limited]>=0) and np.all(speed[limited]<original[limited])
    assert np.all(trace["knownSign"][limited]==0)
    assert np.all(trace["signRangeM"][limited]>=0)
    if np.any(limited):
        _,front,radius,allowance,tau,decel=config["guard"]
        stopping_reserve=speed[limited]*tau+speed[limited]**2/(2*decel)
        free=np.maximum(0,trace["signRangeM"][limited]-front-radius-allowance)
        assert np.allclose(stopping_reserve,free,atol=1e-10)
    sx,sy=trace["signXM"][0],trace["signYM"][0]
    clearance=signed_gap(body_at_pose(body,trace),(sx-.025,sy-.025),(sx+.025,sy+.025))
    trace["clearanceM"]=clearance
    first_change=np.flatnonzero(limited)
    commit=report["firstCommitS"]
    at_commit=at_or_after(trace,"clearanceM",commit)
    result=dict(config=config, score=score, outcome=classify(score), capTicks=int(np.count_nonzero(limited)),
                firstLimitS=float(trace["elapsedS"][first_change[0]]) if len(first_change) else None,
                firstRawReturnS=report["firstRawReturnS"], firstDetectionS=report["firstDetectionS"],
                firstClassificationS=report["firstClassificationS"], firstCommitS=commit,
                gapAtCommitMm=round(1000*at_commit,2) if at_commit is not None else None,
                error=report["error"])
    if result["outcome"]=="held":
        rest=trace["elapsedS"]>=trace["elapsedS"][-1]-1.
        assert np.ptp(trace["xM"][rest])<.001 and np.ptp(trace["yM"][rest])<.001
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("screening",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("native",type=Path,nargs="+")
    parser.add_argument("--raw-screening",type=Path)
    args=parser.parse_args()
    root=Path(__file__).resolve().parent
    body=np.array(json.loads((root/"runtime/src/prod/robot_core/parking_body.json").read_text(encoding="utf-8")))
    screening=json.loads(args.screening.read_text(encoding="utf-8"))
    raw_screening=(json.loads(args.raw_screening.read_text(encoding="utf-8"))
                   if args.raw_screening else [])
    for case in screening+raw_screening:
        case["outcome"]=classify(case["score"])
    native=[score_report(report,folder,body) for folder in args.native
            for report in json.loads((folder/"mission-results.json").read_text(encoding="utf-8"))]
    parity=0
    for case in native:
        config=case["config"]
        comparable=[row for row in screening+raw_screening
                    if all(config[key]==row["config"][key] for key in
                           ("direction","visibilityM","cameraLagS","dynamics","guard","rawRangeM"))
                    and config.get("missFirstRawFrames",0)==row["config"].get("missFirstRawFrames",0)]
        if comparable:
            for reference in comparable:
                assert case["outcome"]==reference["outcome"]
                assert abs(case["score"]["signGapMm"]-reference["score"]["signGapMm"])<.01
                assert abs(case["score"]["elapsedS"]-reference["score"]["elapsedS"])<1e-6
                assert case["capTicks"]==reference["limitedTicks"]
            parity+=1
    score=dict(native=native, screening=screening, rawScreening=raw_screening,
               nativeScreeningParity=parity)
    args.output.write_text(json.dumps(score,indent=2)+"\n",encoding="utf-8")
    for case in native:
        print(case["config"]["id"],case["outcome"],case["score"]["signGapMm"],
              case["gapAtCommitMm"],case["capTicks"])
    for enabled in (False,True):
        items=[case for case in screening if bool(case["config"]["guard"][0])==enabled]
        print("reserve" if enabled else "baseline",
              sum(case["outcome"]=="completed" for case in items),"/",len(items))


if __name__=="__main__":
    main()
