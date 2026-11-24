"""Draw the native arc comparison and all matched physical steering outcomes."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
from matplotlib import pyplot as plt


def plot(study, output):
    fixture = json.loads((study / "data/arc-geometry-fixture.json").read_bytes())
    report = json.loads((study / "results/arc-geometry-results.json").read_bytes())
    sample = (report["exampleCampaign"], report["exampleTrial"])
    rows = {(row["campaign"], row["trial"]): row for row in fixture["observations"]}
    forecast = next(row for row in report["rows"] if (row["campaign"], row["trial"]) == sample)
    pair = next(row for row in report["pairs"] if (row["campaign"], row["selectionTrial"]) == sample)
    a = rows[sample]
    b = rows[sample[0], pair["baselineTrial"]]
    with (study / "results/example-arc.csv").open(encoding="utf-8", newline="") as stream:
        trace = list(csv.DictReader(stream))

    green, blue, slate, rust = "#08735f", "#416581", "#697775", "#a54f3a"
    fig, (arc, pairs) = plt.subplots(1, 2, figsize=(12.65, 5.15), layout="constrained",
                                     gridspec_kw={"width_ratios": (1, 1.25)})
    for ax in (arc, pairs):
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["bottom", "left"]].set_color("#9baaa4")
        ax.set_axisbelow(True)
        ax.grid(color="#dce4e0", linewidth=.7)
        ax.tick_params(labelsize=9)

    for name, color, caption, style in (
            ("Symmetric", slate, "Symmetric 109.9 mm arc", "--"),
            ("Calibrated", green, "Selected radius, geometric path", "-")):
        arc.plot([1000 * float(row[f"forward{name}M"]) for row in trace],
                 [1000 * float(row[f"left{name}M"]) for row in trace],
                 color=color, label=caption, linestyle=style, lw=1.75)
    tail = [1000 * float(trace[-1][key]) for key in ("forwardCalibratedM", "leftCalibratedM")]
    target = [1000 * value for value in a["goalM"]]
    predicted = [1000 * value for value in forecast["predictedEndpointM"]]
    arc.plot([tail[0], predicted[0]], [tail[1], predicted[1]], color=green, linestyle=":", lw=1.4)
    arc.scatter(*predicted, marker="D", color=green, s=32, label="Calibrated endpoint forecast", zorder=5)
    arc.scatter(*(1000 * c for c in a["measuredEndpointM"]), marker="o", facecolor="white",
                edgecolor=green, linewidth=1.8, s=48, label="Measured, selected steer", zorder=6)
    arc.scatter(*(1000 * c for c in b["measuredEndpointM"]), marker="s", facecolor="white",
                edgecolor=blue, linewidth=1.8, s=38, label="Measured, fixed steer", zorder=6)
    arc.scatter(*target, marker="x", color="#a24f3b", linewidth=1.9, s=66, label="Shared virtual target", zorder=6)
    arc.set(xlim=(-132,-81), ylim=(-136,-89), xlabel="Forward from start (mm)", ylabel="Left from start (mm)",
            aspect="equal")
    arc.set_title("v38 wide approach, positive steering", loc="left", fontsize=11)
    arc.legend(frameon=False, loc="upper center", bbox_to_anchor=(.49, -.20),
               ncol=2, fontsize=8.2, columnspacing=1.1)

    labels = []
    for i, result in enumerate(report["pairs"]):
        measured, model = result["observedGainMm"], result["predictedGainMm"]
        color = green if measured > 0 else rust
        pairs.hlines(i, 0, measured, color=color, lw=2.2)
        pairs.scatter(measured, i, s=34, color=color, marker="o", zorder=4)
        pairs.scatter(model, i, s=30, facecolor="white", edgecolor=blue, marker="D", zorder=4)
        direction = "+" if result["sign"] > 0 else "−"
        labels.append(f"{result['campaign']}  {direction}  {result['scenario']}  {result['repeat']}")
    pairs.axvline(0, color=slate, linewidth=1.05)
    pairs.set(yticks=range(len(labels)), yticklabels=labels, ylim=(len(labels)-.4,-.65), xlim=(-2,5.1),
              xlabel="Reduction in error to target (mm)")
    pairs.set_title("Selection compared with fixed steering", loc="left", fontsize=11)
    handles = [
        pairs.scatter([], [], s=34, color=green, label="Measured gain"),
        pairs.scatter([], [], s=34, color=rust, label="Measured loss"),
        pairs.scatter([], [], s=30, facecolor="white", edgecolor=blue, marker="D", label="Model prediction"),
    ]
    pairs.legend(handles=handles, frameon=False, loc="upper center", bbox_to_anchor=(.5,-.20),
                 ncol=3, fontsize=8.2, columnspacing=1.1)
    metadata = {"Date": None} if output.suffix.lower() == ".svg" else None
    matplotlib.rcParams["svg.hashsalt"] = "carltron-parking-arc"
    fig.savefig(output, dpi=180, facecolor="white", metadata=metadata)
    plt.close(fig)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("study", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    plot(args.study, args.output)
