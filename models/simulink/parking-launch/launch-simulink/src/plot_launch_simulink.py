"""Render native Simulink traces with the archived comparison times."""

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
from matplotlib import pyplot as plt
import numpy as np


def render(results, transfer, output):
    report = json.loads((results/"native-verification.json").read_bytes())
    data = json.loads((transfer/"data/transfer-fixture.json").read_bytes())
    pair = np.loadtxt(results/"pair-2-traces.csv",delimiter=",")
    replay = np.loadtxt(results/"logged-mode-traces.csv",delimiter=",")
    threshold = 100*report["thresholdDuty"]
    optical = report["pair2"]
    logged = report["loggedModeDiagnostic"]
    archive = next(r for r in data["attempts"] if r["version"]==logged["version"] and r["slot"]==logged["slot"])
    command = np.array([row[:2] for row in archive["command"] if row[0] <= .67])
    blue, green, orange = "#36566e", "#067d69", "#9a631e"
    fig,axes = plt.subplots(1,2,figsize=(10.8,4.5),layout="constrained")
    for ax in axes:
        ax.set_axisbelow(True)
        ax.spines[["top","right"]].set_visible(False)
        ax.spines[["left","bottom"]].set_color("#a4b5bc")
        ax.grid(axis="y",color="#dce5e7",linewidth=.8)
        ax.axhline(threshold,color="#698277",ls="--",lw=1)
        ax.set(xlabel="Time from first command (s)",ylim=(0,18))
    left,right = axes
    left.set(title="Native model of the 60 cm lane pair",
             ylabel="Requested duty (%)",xlim=(0,1.61))
    left.plot(pair[:,0],100*pair[:,1],color=blue,lw=2,label="Model baseline")
    left.plot(pair[:,0],100*pair[:,2],color=green,lw=2,label="Model preload")
    left.axvline(optical["opticalBaselineS"],color=blue,ls=":",lw=1)
    left.axvline(optical["opticalPreloadS"],color=green,ls=":",lw=1)
    left.text(.04,.96,"Dotted lines mark optical motion",transform=left.transAxes,
              va="top",fontsize=9,color="#53675e")
    left.legend(loc="lower right",frameon=False,fontsize=9)

    right.set(title="The early mode switch in the first baseline start",xlim=(0,.69))
    right.plot(replay[:,0],100*replay[:,1],color=blue,lw=1.8,label="Acquisition-only forecast")
    right.plot(replay[:,0],100*replay[:,2],color=green,lw=2,label="With logged switch")
    right.plot(command[:,0],100*command[:,1],".",color="#263831",ms=4.3,label="Recorded requests")
    right.axvline(logged["loggedSwitchS"],color=orange,ls=":",lw=1.2)
    right.axvline(logged["opticalMotionS"],color="#2d4e3b",ls=":",lw=1.0)
    right.text(logged["loggedSwitchS"]+.009,17.6,"Mode switch",ha="left",va="top",
               fontsize=8.3,color=orange)
    right.text(logged["opticalMotionS"]-.01,17.6,"5 mm optical",ha="right",va="top",
               fontsize=8.3,color="#2d4e3b")
    right.legend(loc="lower right",frameon=False,fontsize=9)
    fig.savefig(output,dpi=170,facecolor="white")
    plt.close(fig)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("results","transfer","output"):
        parser.add_argument(name,type=Path)
    args = parser.parse_args()
    render(args.results,args.transfer,args.output)
