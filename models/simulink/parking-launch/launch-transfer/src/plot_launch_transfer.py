"""Draw the commanded launch regimes and cross-campaign prediction errors."""

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
from matplotlib import pyplot as plt


def plot(study, result_path, output):
    source = json.loads((study / "data/transfer-fixture.json").read_bytes())
    result = json.loads(result_path.read_bytes())
    fig,(duty, times) = plt.subplots(1,2,figsize=(11,4.8),layout="constrained")
    colors = {"baseline":"#39566e", "preload_launch":"#067d69", "frozen":"#9b6417"}
    for ax in (duty,times):
        ax.spines[["top","right"]].set_visible(False)
        ax.spines[["left","bottom"]].set_color("#a7b7ba")
        ax.set_axisbelow(True)
    for slot, variant, label in ((4,"baseline","Baseline"),(3,"preload_launch","With preload")):
        attempt = next(r for r in source["attempts"] if r["version"]=="v73" and r["slot"]==slot)
        scored = next(r for r in result["cases"] if r["version"]=="v73" and r["slot"]==slot)
        t,u = zip(*[(r[0],100*r[1]) for r in attempt["command"] if r[0]<scored["opticalMotionS"]+.07])
        duty.step(t,u,where="post",color=colors[variant],label=label,lw=2)
        duty.axvline(scored["opticalMotionS"],color=colors[variant],ls=":",lw=1.2)
    duty.axhline(6,color="#9bacb1",ls="--",lw=1,label="6% baseline slew switch")
    duty.axhline(100*result["sourceThresholdDuty"],color="#657970",ls="--",lw=1,
                 label="Frozen motion threshold")
    duty.set(title="One measured 60 cm lane pair",xlabel="Time from first command (s)",
             ylabel="Requested duty (%)",xlim=(0,1.60),ylim=(0,20))
    duty.annotate("Dotted lines mark optical motion",(.02,.96),xycoords="axes fraction",
                  ha="left",va="top",color="#52645c",fontsize=9)
    duty.grid(axis="y",color="#dfe7e3")
    duty.legend(loc="lower right",frameon=False,fontsize=8.2)

    labels = []
    for i, row in enumerate(result["cases"]):
        label = f'{row["version"]} · slot {row["slot"]}' + (" *" if not row["completed"] else "")
        labels.append(label)
        opt = row["opticalMotionS"]
        for time, color, marker in ((row["fixedRampPredictionS"],colors["frozen"],"x"),
                                    (row["policyPredictionS"],colors["baseline"],"D")):
            times.plot([time,opt],[i,i],color=color,linewidth=.9,alpha=.6)
            times.plot(time,i,marker,color=color,fillstyle="none",ms=5)
        times.plot(opt,i,"o",color=colors["preload_launch"],ms=5)
    for marker,col,label in (("o",colors["preload_launch"],"Optical"),
                             ("x",colors["frozen"],"Frozen ramp"),("D",colors["baseline"],"Policy slews")):
        times.plot([],[],marker,color=col,label=label,fillstyle="full" if marker=="o" else "none")
    times.set(title="All eight starts, including retries",xlabel="Time to movement (s)",
              xlim=(0,1.75),ylim=(8.6,-.6))
    times.set_yticks(range(len(labels)),labels)
    times.grid(axis="x",color="#dfe7e3")
    times.legend(loc="lower center",ncols=3,frameon=False,fontsize=8.3)
    times.text(.99,.13,"* Full cycle interrupted",transform=times.transAxes,ha="right",
               va="bottom",fontsize=8.5,color="#53615a")
    fig.savefig(output,dpi=170,facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for name in ("study","result","output"):
        cli.add_argument(name,type=Path)
    args = cli.parse_args()
    plot(args.study,args.result,args.output)
