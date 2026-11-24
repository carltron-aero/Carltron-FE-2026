"""Independent checks on MATLAB votes, window predictions, exposure advisories and time bounds."""
import argparse
from collections import Counter
import csv
from itertools import product
import json
import math
from pathlib import Path
from statistics import median


def counts_verdict(labels):
    n=len(labels)
    # Enumerate the possible final winners by assigning all remaining votes
    # to red, to green, and to OTHER. A unique forced colour must win even
    # in its least favourable completion, and no majority must hold in both extremes.
    possibilities=set()
    for fill in ("RED","GREEN","OTHER"):
        final=labels+[fill]*(10-n)
        wins=[c for c in ("RED","GREEN") if final.count(c)>5]
        possibilities.add(wins[0] if wins else "NO_MAJORITY")
    return next(iter(possibilities)) if len(possibilities)==1 else ""


def records(f):
    with f.open(encoding="utf8",newline="") as s:
        return list(csv.DictReader(s))


def check(folder,source=None):
    source=source or folder/"reproduced"
    load=lambda name: json.loads((folder/name).read_bytes())
    inputs,truth,raw=load("inputs.json"),load("outcomes.json"),load("admitted-votes.json")
    cases={e["episode"]: e for e in inputs}
    assert list(cases)==[r["episode"] for r in truth]
    scores=records(source/"decision-comparison.csv")
    gain=records(source/"exposure-comparison.csv")
    fc=records(source/"camera-forecasts.csv")
    assert len(cases)==len(fc)//9==len(gain)//6 and len(fc)==len(scores)
    assert len({(r["Episode"],r["OnsetShiftMs"],r["Model"]) for r in fc})==len(fc)
    for row in fc:
        shift=int(row["OnsetShiftMs"]); case=cases[row["Episode"]]
        eligible=sorted((c for c in case["camera"] if shift<=c["req"]<=shift+4000 and abs(c["age"])<=150),
                        key=lambda c:(c["ready"],c["req"]))
        votes=[]
        for c in eligible:
            at=c["ready"]
            if row["Model"]!="Camera completion":
                after=[w[1] for w in case["workers"] if w[0]>=c["logged"]]
                n=int(row["Model"]=="One extra update")
                if len(after)<=n: continue
                at=after[n]
            if at<=shift+4000: votes.append((c["label"],at,c["id"]))
        votes=votes[:10]
        labels=[v[0] for v in votes]
        assert (len(votes),labels.count("RED"),labels.count("GREEN"))==tuple(int(row[k]) for k in ("Votes","Red","Green"))
        verdict=""
        for n in range(1,len(votes)+1):
            verdict=counts_verdict(labels[:n])
            if verdict:
                assert n==int(row["PrefixCount"]) and math.isclose(votes[n-1][1],float(row["PrefixReadyMs"]),abs_tol=1e-6)
                break
        assert verdict==row["Prefix"]
        assert row["LastCameraId"]==(votes[-1][2] if len(votes)==10 else "")
    for row in gain:
        shift=int(row["OnsetShiftMs"]); n=int(row["Window"])
        events=sorted((c for c in cases[row["Episode"]]["camera"] if c["req"]>=shift and c["ready"]<=shift+4000
                       and abs(c["age"])<=150),key=lambda c:(c["ready"],c["req"]))[:n]
        action="none"
        if len(events)==n:
            labels=[c["label"] for c in events]; bright=dark=0
            for c in events:
                v,y,br,dr=c["quality"]
                bright+=any(a is not None and a>=245 for a in (v,y)) or (br or 0)>=.45
                dark+=any(a is not None and a<=45 for a in (v,y)) or (dr or 0)>=.45
            if counts_verdict(labels)=="NO_MAJORITY" and sum(x!="OTHER" for x in labels)<4:
                if bright>n/2 and bright>dark: action="overexposed"
                if dark>n/2 and dark>bright: action="underexposed"
        assert action==row["Advisory"]
    votes=records(source/"vote-timeline.csv"); assert len(raw)==len(votes)
    for x,v in zip(raw,votes,strict=True):
        assert x["id"]==v["CameraId"] and x["episode"]==v["Episode"]
        if x["offset"]:
            lo=x["startLo"]-x["exposure"]+min(x["offset"])
            hi=x["read"]+.001-x["exposure"]+max(x["offset"])
            assert math.isclose(lo,float(v["UseAgeLowMs"]),abs_tol=1e-5) and math.isclose(hi,float(v["UseAgeHighMs"]),abs_tol=1e-5)
            status="expired" if lo-5>150 else "fresh" if lo-5>=0 and hi+5<=150 else "ambiguous"
        else: status="unscored"
        assert status==v["UseClass150Stress"]
    # Every mathematically final verdict must survive every remaining suffix,
    # including the no-majority branch. Check all complete words independently.
    lookup={}
    for word in product(("RED","GREEN","OTHER"),repeat=10):
        final=counts_verdict(list(word))
        for i in range(1,11):
            prefix=word[:i]
            if prefix not in lookup: lookup[prefix]=counts_verdict(list(prefix))
            assert lookup[prefix] in ("",final)
    main=[r for r in scores if r["Episode"].startswith("2026-06-15") and r["Model"]=="Camera completion"]
    nominal=[r for r in main if r["OnsetShiftMs"]=="0"]
    known=[r for r in nominal if r["FirstWindowReference"]!="UNSCORED"]
    verdicts={}
    for label in ("RED","GREEN","NO_MAJORITY"):
        group=[r for r in known if r["FirstWindowReference"]==label]
        witnesses=[r for r in group if r["PlannerTallyVerdict"]==label]
        verdicts[label]=dict(n=len(group),correct=sum(r["PrefixForecast"]==label for r in group),
              cameraLeadMedianMs=median(float(r["MinLeadMs"]) for r in group),
              plannerWitnesses=len(witnesses),plannerLeadMedianMs=median(float(r["PlannerMinLeadMs"]) for r in witnesses))
    effects=[]
    for shift in ("-40","0","40"):
        for n in ("6","10"):
            subset=[r for r in gain if r["Episode"].startswith("2026-06-15") and r["Window"]==n
                    and r["OnsetShiftMs"]==shift and r["GainQualified"]=="1"]
            alerted=[r for r in subset if r["Advisory"]!="none"]
            good=[r for r in alerted if r["Advisory"]==r["RecordedGain"]]
            effects.append(dict(shiftMs=int(shift),window=int(n),scored=len(subset),actualRetries=sum(r["RecordedGain"]!="none" for r in subset),
                directionMatches=len(good),incorrectAlerts=len(alerted)-len(good),
                missed=sum(r["RecordedGain"]!="none" and r["Advisory"]=="none" for r in subset),
                leadMedianMs=median(float(r["MinLeadMs"]) for r in good) if good else None))
    report=dict(archiveHolds=len(cases), verifiedForecasts=len(fc), verifiedAdvisories=len(gain), verifiedNamedVotes=len(raw),
        completeLabelSequences=3**10, scoredLaterDay=len(known), unscoredLaterDay=len(nominal)-len(known),
        scoredLaterRuns=len({r["Run"] for r in known}),scoredLaterSlots=len({cases[r["Episode"]]["slot"] for r in known}),
        byFirstWindow=verdicts,onsetSensitivity={s:sum(r["PrefixForecast"]==r["FirstWindowReference"] for r in main
            if r["FirstWindowReference"]!="UNSCORED" and r["OnsetShiftMs"]==s) for s in ("-40","0","40")},
        exposureChecks=effects)
    (source/"independent-check.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf8")
    print(json.dumps(report,indent=2))

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("--results",type=Path)
    args=parser.parse_args(); check(args.folder,args.results)
