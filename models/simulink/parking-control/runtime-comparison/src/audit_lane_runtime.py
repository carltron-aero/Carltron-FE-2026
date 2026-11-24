"""Verify native controller calls and quantify their sensitivity to brake assumptions."""

import argparse
import csv
from collections import defaultdict
from itertools import groupby
import json
from pathlib import Path

from lane_runtime_bridge import RuntimeLane


ARMS = ("baseline", "targetRolling", "targetDelayed", "targetImmediate")


def rows(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def p95(values):
    values = sorted(values)
    at = .95*(len(values)-1)
    index = int(at)
    return values[index]+(at-index)*(values[min(index+1,len(values)-1)]-values[index])


def pulse_ranges(trace, dt):
    for zero, samples in groupby(trace, key=lambda sample: sample["duty"]==0.0):
        samples = list(samples)
        if zero:
            end = samples[-1]["timeS"]
            yield {"startS": samples[0]["timeS"], "durationMs": round(len(samples)*dt*1000, 4),
                   "startMps": samples[0]["simulatedMps"], "rightCensored": end==trace[-1]["timeS"]}


def audit(root, parking):
    fixture = json.loads((parking/"data/approach-fixture.json").read_bytes())
    held = json.loads((parking/"brake-response/results/brake-scores.json").read_bytes())
    band = held["evaluatedWithinFitSpeedMps"]
    dt = fixture["stepS"]
    source = root/"data/production"
    receipt = json.loads((source/"source.json").read_bytes())
    files = root/"results"
    traces = defaultdict(list)
    for row in rows(files/"production-lane-traces.csv"):
        arm = row.pop("arm")
        case = int(row.pop("caseId"))
        traces[case,arm].append({key:float(value) for key,value in row.items()})
    commands = defaultdict(list)
    for row in rows(parking/"data/approach-commands.csv"):
        commands[int(row["caseId"])].append(row)
    assert set(traces)=={(case["id"],arm) for case in fixture["cases"] for arm in ARMS}
    summary = {"cases":len(fixture["cases"]),"controllerSource":receipt,"stepS":dt}
    verified, maximum_error = 0, 0.
    simulated = {}
    all_pulses = []
    by_profile = {}
    for arm in ARMS:
        terminal, above, pulses = [], [], []
        policy = "baseline" if arm=="baseline" else "target-model"
        for case in fixture["cases"]:
            case_id = case["id"]
            trace = traces[case_id,arm]
            runtime = RuntimeLane(source,case["initialSpeedMps"],policy)
            profile_errors = []
            assert len(trace)==case["samples"]==len(commands[case_id])
            for tick, (row, command) in enumerate(zip(trace,commands[case_id],strict=True)):
                assert abs(row["timeS"]-dt*tick)<1e-11
                assert abs(row["capMps"]-float(command["targetMps"]))<1e-12
                result = runtime.step(row["capMps"],row["simulatedMps"],dt,row["simulatedProgressM"])
                errors = [abs(value-row[key]) for value,key in zip(result,("targetMps","duty","appliedTargetModel"),strict=True)]
                maximum_error = max(maximum_error,*errors)
                assert errors[2]==0 and errors[0]<1e-11 and errors[1]<1e-11,(case_id,arm,tick,errors)
                verified += 1
                if row["capMps"]<=.18:
                    residual = row["simulatedMps"]-row["capMps"]
                    terminal.append(abs(residual))
                    profile_errors.append(abs(residual))
                    above.append(max(0,residual))
            if profile_errors:
                by_profile.setdefault(case_id,{})[arm] = p95(profile_errors)
            pulses.extend({"caseId":case_id,"arm":arm,**pulse} for pulse in pulse_ranges(trace,dt))
        if arm=="baseline":
            assert not pulses, "A baseline zero command would also need the alternative brake plant."
        simulated[arm] = {"terminalTicks":len(terminal),"terminalAbsoluteErrorP95Mps":p95(terminal),
                          "terminalAboveCapP95Mps":p95(above),"zeroDutySpells":len(pulses),
                          "spellsStartingOutsideEvaluationBand":sum(not band[0]<=p["startMps"]<=band[1] for p in pulses),
                          "zeroDutySpellsUnder120Ms":sum(p["durationMs"]<120 and not p["rightCensored"] for p in pulses),
                          "rightCensoredSpells":sum(p["rightCensored"] for p in pulses)}
        all_pulses.extend(pulses)
    shadow_pulses = []
    for case in fixture["cases"]:
        runtime = RuntimeLane(source,case["initialSpeedMps"],"target-model")
        progress, last = 0., case["initialSpeedMps"]
        trace = []
        for i, command in enumerate(commands[case["id"]]):
            velocity = float(command["recordedOtosMps"])
            if i:
                progress += dt*(velocity+last)/2
            _,duty,_ = runtime.step(float(command["targetMps"]),velocity,dt,progress)
            trace.append({"timeS":i*dt,"duty":duty,"simulatedMps":velocity})
            last=velocity
        shadow_pulses.extend({"caseId":case["id"],"arm":"shadow",**pulse} for pulse in pulse_ranges(trace,dt))
    summary.update({"verifiedNativeControllerTicks":verified,"maximumControllerDifference":maximum_error,
                    "simulated":simulated,"heldOutFullBrakeEvaluationBandMps":band,
                    "terminalProfiles":len(by_profile),
                    "improvedProfilesAgainstBaseline":{arm:sum(outcome[arm]<outcome["baseline"]
                        for outcome in by_profile.values()) for arm in ARMS[1:]},
                    "profiles":by_profile,
                    "shadow":{"zeroDutySpells":len(shadow_pulses),
                              "affectedProfiles":len({p["caseId"] for p in shadow_pulses}),
                              "rightCensoredSpells":sum(p["rightCensored"] for p in shadow_pulses)}})
    (files/"production-lane-summary.json").write_text(json.dumps(summary,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    with (files/"full-brake-spells.csv").open("w",newline="",encoding="utf-8") as stream:
        writer = csv.DictWriter(stream,fieldnames=["caseId","arm","startS","durationMs","startMps","rightCensored"])
        writer.writeheader()
        writer.writerows(all_pulses+shadow_pulses)
    print(json.dumps(summary,indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root",type=Path)
    parser.add_argument("parking",type=Path)
    args=parser.parse_args()
    audit(args.root,args.parking)
