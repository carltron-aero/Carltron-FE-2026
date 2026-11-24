"""Plot a short pulse and the pooled errors from the native controller replay."""

import argparse
from collections import defaultdict
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from audit_lane_runtime import ARMS, rows


LABELS = ("Production baseline", "Target · rolling response", "Target · 15 ms brake delay",
          "Target · immediate brake")
COLORS = ("#a24a32", "#685c9e", "#03756b", "#236795")


def render(root):
    output = root / "results"
    report = json.loads((output/"production-lane-summary.json").read_bytes())
    trace = defaultdict(list)
    for row in rows(output/"production-lane-traces.csv"):
        trace[int(row["caseId"]),row["arm"]].append({key:float(row[key]) for key in
                                                   ("timeS","capMps","simulatedMps","duty")})
    pulses = rows(output/"full-brake-spells.csv")
    case_id = max(report["profiles"],key=lambda key:abs(report["profiles"][key]["targetImmediate"]-
                                                         report["profiles"][key]["targetDelayed"]))
    case = int(case_id)
    fig,(profile,score) = plt.subplots(1,2,figsize=(11.2,4.2),width_ratios=(1.65,1),layout="constrained")
    selected = trace[case,"baseline"]
    clock = [row["timeS"] for row in selected]
    profile.step(clock,[row["capMps"] for row in selected],label="Recorded request used as cap",
                 color="#343f42",lw=1.65,linestyle=":",where="post")
    for i,arm in enumerate(ARMS):
        items = trace[case,arm]
        style = "--" if arm=="targetImmediate" else "-"
        profile.plot(clock,[row["simulatedMps"] for row in items],style,color=COLORS[i],label=LABELS[i],lw=1.6)
    for pulse in pulses:
        if pulse["arm"]=="targetImmediate" and int(pulse["caseId"])==case:
            start=float(pulse["startS"])
            profile.axvspan(start,start+float(pulse["durationMs"])/1000,color=COLORS[-1],alpha=.22,zorder=0)
    first = next(row["timeS"] for row in selected if row["capMps"]<=.18)
    profile.set(xlim=(max(0,first-.35),clock[-1]+.01),xlabel="Time since profile starts (s)",
                ylabel="Longitudinal speed (m/s)",title=f"Profile {case} · brake-response sensitivity")
    profile.legend(loc="best",fontsize=8,frameon=False)
    score.set(xlabel="Terminal absolute speed error P95 (m/s)",title="504 terminal samples per policy")
    errors=[report["simulated"][arm]["terminalAbsoluteErrorP95Mps"] for arm in ARMS]
    patches=score.barh(LABELS,errors,color=COLORS,height=.53)
    score.bar_label(patches,labels=[f"{value:.3f}" for value in errors],padding=5,fontsize=9)
    score.invert_yaxis()
    score.set_xlim(0,max(errors)*1.22)
    for axis in (score,profile):
        axis.grid(alpha=.18)
        axis.spines[["right","top"]].set_visible(False)
        axis.set_axisbelow(True)
    fig.savefig(output/"production-lane-comparison.png",dpi=180,facecolor="white")
    plt.close(fig)
    print(f"Profile {case} illustrates the largest per-profile difference between the two brake assumptions.")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root",type=Path)
    render(parser.parse_args().root)
