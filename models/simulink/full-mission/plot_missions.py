"""Generate the journal figure from the saved native trajectories."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

from check_missions import load_trace


def plot(results, output):
    base = load_trace(results/"late-green"/"trajectory.csv")
    perturbed = load_trace(results/"authorization-gap"/"trajectory.csv")
    t = perturbed["elapsedS"]
    silent = perturbed["commandSilence"] > 0
    expired = perturbed["expired"] > 0
    assert np.any(silent) and np.any(expired)
    color = "#08736b"
    dark = "#17323f"
    plt.rcParams.update({"font.size": 10.5, "axes.labelcolor": dark, "text.color": dark,
                         "xtick.color": dark, "ytick.color": dark, "font.family": "DejaVu Sans"})
    fig, (field, speed) = plt.subplots(1, 2, figsize=(11, 4.2), gridspec_kw={"width_ratios": [1, 1.35]})
    fig.subplots_adjust(left=.07, right=.98, top=.87, bottom=.16,wspace=.24)
    field.set_title("A. Departure, three laps and reverse park",loc="left",fontsize=11.3,fontweight="bold")
    field.add_patch(Rectangle((-1.5,-1.5),3,3,fill=False,color="#6c8794",lw=1))
    field.add_patch(Rectangle((-.5,-.5),1,1,facecolor="#e7eef2",edgecolor="#b0c4cf"))
    field.add_patch(Rectangle((.155,-1.5),.345,.2,fill=False,linestyle="--",color="#667a83"))
    field.plot(base["xM"],base["yM"],color="#4c7b9d",linewidth=1.4,label="Rear-axle path")
    reverse = (base["signRetreat"]>0) & (base["targetMps"]<0)
    field.plot(np.where(reverse,base["xM"],np.nan),np.where(reverse,base["yM"],np.nan),
               color="#d48322",linewidth=2.5,label="Late sign retreat")
    sx, sy = base["signXM"][0], base["signYM"][0]
    field.add_patch(Rectangle((sx-.025,sy-.025),.05,.05,color=color,linewidth=1))
    field.text(sx-.04,sy-.14,"Green sign",fontsize=8,color=color,ha="center")
    field.scatter(base["xM"][-1],base["yM"][-1],marker="s",s=22,color=dark,zorder=4)
    field.set_xlim(-1.54,1.54); field.set_ylim(-1.54,1.54); field.set_aspect("equal")
    field.set_xlabel("Field X (m)"); field.set_ylabel("Field Y (m)")
    field.legend(loc="upper left",bbox_to_anchor=(.02,.83),frameon=True,framealpha=.94,fontsize=8)
    speed.set_title("B. Withholding authorizations for 160 ms",loc="left",fontsize=11.3,fontweight="bold")
    a,b=t[silent][[0,-1]]
    first,last=t[expired][[0,-1]]
    speed.axvspan(a,b+.01,color="#f1d7d1",label="No new authorizations")
    speed.axvspan(first,last+.01,color="#b45442",alpha=.32,label="Expired output")
    speed.plot(t,perturbed["speedMps"],color=color,lw=2,label="Vehicle speed")
    speed.step(t,perturbed["targetMps"],where="post",color="#456683",lw=1.4,label="Authorized speed request")
    speed.set_xlim(a-.2,b+.30)
    speed.set_ylim(-.02,max(.74,float(np.max(perturbed["speedMps"]))+.04))
    speed.set_xlabel("Time from simulation start (s)"); speed.set_ylabel("Speed (m/s)")
    speed.legend(loc="upper center",bbox_to_anchor=(.5,-.21),ncol=2,fontsize=8,frameon=False)
    for axis in (field,speed):
        axis.spines[["top","right"]].set_visible(False)
    speed.grid(axis="y",alpha=.21)
    fig.savefig(output,dpi=180,pad_inches=.12,bbox_inches="tight",facecolor="white")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results",type=Path)
    parser.add_argument("output",type=Path)
    args = parser.parse_args()
    plot(args.results,args.output)
