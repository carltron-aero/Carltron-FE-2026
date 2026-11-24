"""Generate the verification map and the counterfactual first approach."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib.colors import ListedColormap
import matplotlib.pyplot as plt
import numpy as np

from check_missions import load_trace


PALETTE={"completed":("#16796b",1),"held":("#e5ba63",0),
         "contact":("#cb5c63",2),"wrong side":("#cb5c63",2),"incomplete":("#e5ba63",0)}


def plot(report, native, output):
    plt.rcParams.update({"font.size":10,"font.family":"DejaVu Sans","text.color":"#17343f"})
    figure, axes=plt.subplots(2,2,figsize=(10.4,7.0),gridspec_kw={"height_ratios":[1,1.05]})
    figure.subplots_adjust(left=.10,right=.98,top=.91,bottom=.09,wspace=.33,hspace=.52)
    figure.suptitle("A stopping reserve changes which late-sign missions finish",
                    fontsize=16,weight="bold",x=.10,ha="left",y=.985)
    items=report["screening"]
    distances=sorted({case["config"]["visibilityM"] for case in items})
    lags=sorted({case["config"]["cameraLagS"] for case in items})
    for n in range(2):
        ax=axes[0,n]
        entries={(r["config"]["visibilityM"],r["config"]["cameraLagS"]):r for r in items
                 if r["config"]["guard"][0]==n}
        classes=[[PALETTE[entries[d,l]["outcome"]][1] for l in lags] for d in distances]
        ax.imshow(classes,origin="lower",aspect="auto",cmap=ListedColormap(["#e5ba63","#16796b","#cb5c63"]),
                  vmin=0,vmax=2,interpolation="none")
        for i,d in enumerate(distances):
            for j,lag in enumerate(lags):
                result=entries[d,lag]
                complete=result["outcome"]=="completed"
                label="Parked" if complete else ("Held" if result["outcome"]=="held" else "Failed")
                ax.text(j,i,label,ha="center",va="center",fontsize=9,
                        color="white" if complete else "#342a13",weight="bold")
        ax.set_xticks(list(range(len(lags))),[str(round(1000*l)) for l in lags])
        ax.set_yticks(list(range(len(distances))),[str(round(100*d)) for d in distances])
        ax.set_xlabel("Added colour delivery delay (ms)")
        ax.set_ylabel("First-sight threshold (cm)")
        label="Baseline controller" if n==0 else "With range-only speed cap"
        count=sum(r["outcome"]=="completed" for r in entries.values())
        ax.set_title(f"{label} · {count}/{len(entries)} completed",loc="left",weight="bold")
        ax.set_xticks(np.arange(-.5,len(lags),1),minor=True)
        ax.set_yticks(np.arange(-.5,len(distances),1),minor=True)
        ax.grid(which="minor",color="white",linewidth=2)
        ax.tick_params(which="minor",length=0)
        for spine in ax.spines.values():
            spine.set_visible(False)

    labels=("Baseline","With speed cap")
    colours=("#456b97","#16796b")
    read=["v28-reference","v28-reserve"]
    operating=[load_trace(native / case / "trajectory.csv") for case in read]
    cases={r["config"]["id"]:r for r in report["native"]}
    commands,closeup=axes[1]
    for i,trace in enumerate(operating):
        t=trace["elapsedS"]
        commands.plot(t,trace["speedMps"],c=colours[i],lw=1.6,label=labels[i])
        visible=(t>=6.7)&(t<=12.1)
        closeup.plot(trace["xM"][visible],trace["yM"][visible],c=colours[i],lw=1.8,label=labels[i])
        point=np.searchsorted(t,cases[read[i]]["firstCommitS"]-1e-6)
        commands.scatter(t[point],trace["speedMps"][point],marker="D",s=25,c=colours[i],zorder=3)
        closeup.scatter(trace["xM"][point],trace["yM"][point],marker="D",s=25,c=colours[i],zorder=3)
    commands.axhline(0,color="#a5b6be",linewidth=.8)
    commands.axvspan(cases["v28-reserve"]["firstLimitS"], cases["v28-reserve"]["firstLimitS"]+.8,
                     color="#a3d0ba",alpha=.27,label="80 capped ticks")
    commands.set_xlim(6.7,12.1)
    commands.set_ylabel("Simulated speed (m/s)")
    commands.set_xlabel("Time since start (s)")
    commands.legend(fontsize=8,frameon=False,loc="lower left")
    commands.set_title("The baseline holds. The candidate can retreat.",loc="left",weight="bold")
    closeup.add_patch(plt.Rectangle((.875,-.025),.05,.05,facecolor="#e5ba63",edgecolor="#83632c"))
    closeup.text(.85,.04,"Sign",fontsize=9)
    closeup.axhline(0,color="#c7d3d7",linewidth=.8)
    closeup.set_aspect("equal")
    closeup.set_xlim(.68,1.20)
    closeup.set_ylim(-.70,.16)
    closeup.set_xlabel("Field X (m)")
    closeup.set_ylabel("Field Y (m)")
    closeup.set_title("Rear axle at colour commitment (◆)",loc="left",weight="bold")
    for axis in axes[1]:
        axis.spines[["top","right"]].set_visible(False)
    figure.savefig(output,dpi=180,bbox_inches="tight",facecolor="white")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("score",type=Path)
    parser.add_argument("native",type=Path)
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    plot(json.loads(args.score.read_text(encoding="utf-8")),args.native,args.output)
