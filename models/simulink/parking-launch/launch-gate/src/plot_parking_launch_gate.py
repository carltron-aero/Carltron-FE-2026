"""Draw the early baseline switch using the saved MATLAB result and sensor traces."""

import argparse
import json
from math import cos, sin
from pathlib import Path
from statistics import median

import matplotlib.pyplot as plt


def read(path):
    return json.loads(path.read_bytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("parking", "result", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    gate = read(args.parking / "launch-gate/data/gate-fixture.json")
    transfer = read(args.parking / "launch-transfer/data/transfer-fixture.json")
    result = read(args.result)
    case = max(result["cases"], key=lambda row: row["opticalMinusSwitchMs"])
    key = case["run"], case["slot"]
    sensor, = (row for row in gate["attempts"] if (row["run"], row["slot"]) == key)
    trial, = (row for row in transfer["attempts"] if (row["run"], row["slot"]) == key)

    t, _, _, heading, vx, vy = zip(*sensor["inputs"])
    speed = [1000 * (x * cos(h) + y * sin(h)) for h, x, y in zip(heading, vx, vy)]
    quiet = [row for row in trial["optical"] if -.25 <= row[0] < -.025]
    x0 = median(row[1] for row in quiet)
    y0 = median(row[2] for row in quiet)
    lane = trial["laneHeadingRad"]
    optical = [(tt, (x - x0) * cos(lane) + (y - y0) * sin(lane))
               for tt, x, y in trial["optical"]]
    logged = case["loggedSwitchMs"] / 1000
    cross = case["optical5MmMs"] / 1000
    repeated = case["baselineReplay"]["twoFreshPosesMs"][1] / 1000
    at_cross = min(optical, key=lambda row: abs(row[0] - cross))[1]

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10.5,
                         "axes.labelcolor": "#243146", "axes.titlesize": 11.5})
    fig, (top, bottom) = plt.subplots(2, 1, sharex=True, figsize=(8.5, 5.0), layout="constrained")
    fig.suptitle("Early parking launch on the baseline controller", x=.08, ha="left", weight="bold")
    top.plot(t, speed, color="#325d97", marker="o", ms=3.8, lw=1.4)
    top.axhline(10, color="#7e8895", ls="--", lw=1)
    top.set_ylim(-9, 85)
    top.set_ylabel("Onboard forward speed\n(mm/s)")
    top.annotate("10 mm/s gate", (.15, 11), xytext=(4, 4), textcoords="offset points",
                 color="#526176", fontsize=9)

    optical_t, optical_x = zip(*optical)
    bottom.plot(optical_t, optical_x, color="#217c70", marker="o", ms=4.3, lw=1.4)
    bottom.axhline(5, color="#7e8895", ls="--", lw=1)
    bottom.set_xlim(.15, .69)
    bottom.set_ylim(-1.3, 15.5)
    bottom.set_xlabel("Time from first approach command (s)")
    bottom.set_ylabel("Optical forward travel\n(mm)")
    bottom.annotate("5 mm in two frames", (.15, 5), xytext=(4, 5), textcoords="offset points",
                    color="#526176", fontsize=9)

    for axis in (top, bottom):
        axis.spines[["top", "right"]].set_visible(False)
        axis.spines[["bottom", "left"]].set_color("#bbc5d2")
        axis.tick_params(colors="#526176", length=3)
        axis.grid(axis="y", color="#e6ebf1", lw=.75, zorder=0)
        axis.axvline(logged, color="#a75020", lw=1.5, zorder=2)
    top.annotate(f"Logged switch\n{logged:.3f} s", (logged, 68), xytext=(-6, 1), textcoords="offset points",
                 ha="right", va="center", color="#91431d")
    top.axvline(repeated, color="#325d97", ls=":", lw=1.5)
    top.annotate(f"Two-pose replay\n{repeated:.3f} s", (repeated, 68), xytext=(-6, 1),
                 textcoords="offset points", ha="right", va="center", color="#325d97")
    half_span_s = result["opticalTimestampPerturbationMs"] / 1000
    bottom.axvspan(cross - half_span_s, cross + half_span_s, color="#217c70", alpha=.10, zorder=0)
    bottom.annotate(f"Optical 5 mm\n{cross:.3f} s", (cross, at_cross), xytext=(-15, 24),
                    textcoords="offset points", ha="right", color="#217c70",
                    arrowprops={"arrowstyle": "-", "color": "#217c70"})
    fig.savefig(args.output, dpi=170, facecolor="white")


if __name__ == "__main__":
    main()
