"""Recompute the Open session voltage estimates and earlier optical side checks."""

import csv
from datetime import datetime
import json
from math import radians
from pathlib import Path
from statistics import median

from clearance_geometry import rectangle, signed_distance, transform


DATA = Path(__file__).resolve().parents[2] / "docs/testing/field-evidence"


def voltage(pack_readings, n_packs, duration, uptime):
    start, end = pack_readings
    if not 0 <= uptime <= duration or duration <= 0:
        raise ValueError("The estimated time is outside the powered session")
    return n_packs * (start + (end - start) * uptime / duration)


def check_battery():
    context = json.loads((DATA / "open-power.json").read_bytes())
    with (DATA / "open-power-runs.csv").open(newline="", encoding="utf-8") as file:
        runs = list(csv.DictReader(file))
    duration_s = context["approximate_session_minutes"] * 60
    readings = context["start_pack_v"], context["shutdown_pack_v"]
    packs = context["series_packs"]
    clock_offsets = [datetime.fromisoformat(r["process_wall_time"]).timestamp()
                     - float(r["process_uptime_s"]) for r in runs]
    if len(runs) != 16 or max(clock_offsets) - min(clock_offsets) > 2:
        raise ValueError("The starts are inconsistent with the same Pi clock session")
    starts = [float(run["trigger_uptime_s"]) for run in runs]
    for row, t in zip(runs, starts, strict=True):
        if abs(float(row["estimated_series_v"]) - voltage(readings, packs, duration_s, t)) > .0005:
            raise ValueError(f"{row['run']}: voltage estimate changed")
    print(f"Open session: {len(runs)} starts recorded at Pi uptime {starts[0]/60:.1f}–{starts[-1]/60:.1f} min.")
    print(f"Estimated series voltage at these starts: {voltage(readings, packs, duration_s, starts[0]):.2f}"
          f" to {voltage(readings, packs, duration_s, starts[-1]):.2f} V (linear interpolation).")
    for direction, groups in context["matched_runs"].items():
        early = [float(r["duty_percent"]) for r in runs if int(r["number"]) in groups["early"]]
        late = [float(r["duty_percent"]) for r in runs if int(r["number"]) in groups["late"]]
        print(f"{direction}: matched early to late median duty {median(early):.1f}% to {median(late):.1f}%.")


def check_optical():
    audit = json.loads((DATA / "optical-crossings.json").read_bytes())
    with (DATA / "optical-poses.csv").open(newline="", encoding="utf-8") as file:
        poses = [(float(r["elapsed_s"]), float(r["rear_x_mm"]), float(r["rear_y_mm"]))
                 for r in csv.DictReader(file)]
    offsets = []
    checked = set()
    for crossing in audit["crossings"]:
        a = poses[crossing["before"]]
        b = poses[crossing["before"] + 1]
        section, row, gate = audit["slots"][crossing["sign"]].split("_")
        along = 1 if section in {"bottom", "top"} else 2
        across = 3 - along
        location = 1000 + 10 * int(gate)
        toward_inner = 1 if section in {"left", "bottom"} else -1
        sign_across = 10 * int(row) if toward_inner == 1 else 3000 - 10 * int(row)
        identity = crossing["sign"], crossing["lap"]
        if identity in checked or not (0 < b[0] - a[0] <= .30 and
                                       (a[along] - location) * (b[along] - location) <= 0
                                       and a[along] != b[along]):
            raise ValueError(f"Unqualified crossing bracket: {identity}")
        fraction = (location - a[along]) / (b[along] - a[along])
        offset = toward_inner * (sign_across - (a[across] + fraction * (b[across] - a[across])))
        color, height = audit["signs"][crossing["sign"]]
        # This clockwise course requires the inside for red, reversed for 50/150 mm.
        expected = "inner" if (color == "red") == (height == 100) else "outer"
        if (expected != crossing["expected_side"] or
                ("outer" if offset > 0 else "inner") != expected or abs(offset - crossing["offset_mm"]) > .051):
            raise ValueError(f"Crossing offset or passing side changed: {identity}")
        checked.add(identity)
        offsets.append(offset)
    if checked != {(name, lap) for name in audit["slots"] for lap in (1, 2, 3)}:
        raise ValueError("Some optical crossings are missing")
    print(f"Earlier physical run {audit['run']}: {len(checked)} correct-side crossings from optical trajectories. "
          f"Smallest absolute rear-axle offset {min(map(abs, offsets)):.1f} mm.")
    check_body_clearance(audit, poses)


def check_body_clearance(audit, poses):
    body = json.loads((DATA / "optical-body-clearance.json").read_bytes())
    if body["run"] != audit["run"]:
        raise ValueError("Heading samples belong to a different run")
    signs = {}
    half_width = body["sign_width_m"] / 2
    for sign, slot in audit["slots"].items():
        section, row, gate = slot.split("_")
        along, across = 1 + int(gate) / 100, int(row) / 100
        x, y = {"bottom": (along, across), "top": (along, 3 - across),
                "left": (across, along), "right": (3 - across, along)}[section]
        signs[sign] = rectangle(x - half_width, y - half_width, x + half_width, y + half_width)
    footprints = [transform(body["outline_m"], (x / 1000, y / 1000, radians(heading)))
                  for (_, x, y), heading in zip(poses, body["heading_deg"], strict=True)]
    gaps = {sign: round(1000 * min(signed_distance(footprint, face) for footprint in footprints), 1)
            for sign, face in signs.items()}
    if gaps != body["expected_min_gap_mm"]:
        raise ValueError("A sampled sign clearance does not match the saved reference")
    print(f"Optical footprint check: {len(footprints)} sampled poses against {len(signs)} nominal sign footprints; "
          f"smallest sampled body-to-sign gap {min(gaps.values()):.1f} mm.")


if __name__ == "__main__":
    check_battery()
    check_optical()
