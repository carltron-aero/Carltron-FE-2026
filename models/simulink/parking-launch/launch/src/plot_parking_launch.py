"""Plot the measured launch ramps and the held-out onset predictions."""

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
from matplotlib import pyplot as plt


def plot(study, output):
    data = json.loads((study / "data/launch-fixture.json").read_bytes())
    analysis = json.loads((study / "launch-results.json").read_bytes())
    threshold = 100 * analysis["fit"]["thresholdDuty"]
    fixed = analysis["fit"]["fixedDelayS"]
    template = dict(baseline="#39566e", preload="#067d69", threshold="#865821")
    figure, (duty, times) = plt.subplots(1, 2, figsize=(10.8, 4.05), layout="constrained",
                                       gridspec_kw={"width_ratios": (1.05, 1)})
    for axis in (duty, times):
        axis.spines[["top", "right"]].set_visible(False)
        axis.spines[["left", "bottom"]].set_color("#9bacb1")
        axis.grid(axis="y" if axis==duty else "x", color="#dce5e7", linewidth=.8)
        axis.set_axisbelow(True)

    for cycle, arm, label in ((1, "baseline", "Without preload"), (2, "preload", "With preload")):
        case = data["cases"][cycle-1]
        t, applied = zip(*[[x,100*y] for x,y in case["applied"] if 0<=x<=.80])
        duty.step([0,*t],[0,*applied],where="post",color=template[arm],label=label,linewidth=2)
    duty.axhline(threshold,color=template["threshold"],ls="--",lw=1.2,
                 label=f"Fitted threshold ({threshold:.1f}%)")
    duty.set(title="Applied duty in the first pair",xlabel="Time from first approach command (s)",
             ylabel="Effective forward duty (%)",xlim=(0,.70),ylim=(0,34))
    duty.legend(loc="lower right",frameon=False,fontsize=8.5)

    preloaded = [r for r in analysis["results"] if r["variant"]=="preload_launch"]
    for i, r in enumerate(preloaded):
        measured = r["opticalMotionS"]
        predicted = r["predictedMotionS"]
        times.plot([predicted, measured],[i,i],color="#829594",lw=1.2)
        times.plot(measured,i,"o",color=template["preload"],label="Optical motion" if i==0 else None)
        times.plot(predicted,i,"s",mfc="white",mec=template["baseline"],ms=6,
                   label="Duty-ramp model" if i==0 else None)
    times.axvline(fixed,linestyle="--",color=template["threshold"],lw=1.2,label="Fixed delay")
    times.set(title="Predictions on four preload runs",xlabel="Time to movement (s)",
              xlim=(0,.61),ylim=(3.6,-.65))
    times.set_yticks(range(len(preloaded)),[f"Cycle {r['cycle']}" for r in preloaded])
    times.legend(loc="upper center",bbox_to_anchor=(.62,1.0),frameon=False,fontsize=8.5)
    figure.savefig(output,dpi=170,facecolor="white")
    plt.close(figure)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("study",type=Path)
    p.add_argument("output",type=Path)
    values = p.parse_args()
    plot(values.study,values.output)
