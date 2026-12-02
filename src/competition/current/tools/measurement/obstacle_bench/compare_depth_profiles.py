"""Cross-check class-specific ToF response against unseen stations and field captures."""

import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from score_obstacle_holds import slots


HEIGHTS = (50, 100, 150)
FEATURE_PENALTY = np.diag([2., 6., 6., 6.])
METHODS = ("nominal", "class_median", "view_profile")
SLOTS = {key: tuple(point + 1.5) for section in ("bottom", "left", "top", "right")
         for key, point in slots(section)}


def stationary_rows(paths):
    for path in paths:
        for take in json.loads(path.read_bytes())["takes"]:
            if take["status"] != "complete" or take["height_mm"] not in HEIGHTS:
                continue
            for side, sensor in take["depth"].items():
                top, projected = sensor["singles"], sensor["singles_projected"]
                geometry = sensor["geometry"]
                bearing = geometry["bearing_deg"]
                axial = geometry["range_m"] * math.cos(math.radians(bearing))
                value = (float(np.median((np.asarray(top) + projected) / 2))
                         if len(top) >= 5 and abs(bearing) <= 33 else None)
                yield dict(group=take["group"], identity=take["case"], side=side,
                           height=take["height_mm"], axial=axial, bearing=bearing, value=value)


def field_depth_geometry(row, side):
    heading = math.radians(row["heading_deg"])
    x, y = row["rear_axle_m"]
    gx, gy = SLOTS[row["slot"]]
    handedness = 1 if side == "left" else -1
    lx = x + .1741 * math.cos(heading) - handedness * .02275 * math.sin(heading)
    ly = y + .1741 * math.sin(heading) + handedness * .02275 * math.cos(heading)
    angle = math.atan2(gy - ly, gx - lx) - heading - math.radians(handedness * 29)
    return math.hypot(gy - ly, gx - lx) * math.cos(angle), math.degrees(math.remainder(angle, 2 * math.pi))


def field_rows(paths):
    for path in paths:
        seen = set()
        for row in json.loads(path.read_bytes())["observations"]:
            for side, view in row["tof_dynamic"].items():
                if side not in row["depth_received_s"]:
                    continue
                key = row["slot"], side, row["depth_received_s"][side]
                if key in seen:
                    continue
                seen.add(key)
                axial, bearing = field_depth_geometry(row, side)
                if not .18 <= axial <= 1.65 or abs(bearing) > 33:
                    continue
                yield dict(group=path.stem, identity=row["sign"] or "empty", side=side,
                           height=row["height_mm"] or 0, axial=axial, bearing=bearing,
                           value=(view["top_mm"] + view["row_top_mm"]) / 2 if view else None)


def features(row):
    return [1., (row["axial"] - .75) / .5, (abs(row["bearing"]) - 16.) / 16.,
            1. if row["side"] == "left" else -1.]


def fit(rows):
    profiles = {}
    for height in HEIGHTS:
        training = [r for r in rows if r["height"] == height and r["value"] is not None]
        if not training:
            raise ValueError(f"No qualified stationary samples for {height} mm")
        inputs = np.array([features(r) for r in training])
        observed = np.array([r["value"] for r in training])
        shift = np.linalg.solve(inputs.T @ inputs + FEATURE_PENALTY, inputs.T @ (observed - height))
        profiles[height] = dict(take_views=len(training), median=float(np.median(observed)),
                                shift=shift.tolist())
    return profiles


def evaluate(row, profiles):
    if row["value"] is None:
        return {method: None for method in METHODS}
    expected = {
        "nominal": HEIGHTS,
        "class_median": [profiles[h]["median"] for h in HEIGHTS],
        "view_profile": [h + np.dot(features(row), profiles[h]["shift"]) for h in HEIGHTS],
    }
    result = {}
    for method, centres in expected.items():
        nearest, runner_up, _ = sorted((abs(row["value"] - centre), h)
                                       for h, centre in zip(HEIGHTS, centres))
        result[method] = (nearest[1], nearest[0] <= 18. and runner_up[0] - nearest[0] >= 10.)
    return result


def profile_height(row, side, view, profiles):
    measured, projected = view["top_mm"], view["row_top_mm"]
    if abs(measured - projected) > 18.:
        return None
    axial, bearing = field_depth_geometry(row, side)
    answer = evaluate(dict(axial=axial, bearing=bearing, side=side,
                           value=(measured + projected) / 2), profiles)["view_profile"]
    return answer[0] if answer[1] else None


def count(rows_with_profile):
    counts = defaultdict(lambda: defaultdict(Counter))
    for row, profile in rows_with_profile:
        groups = ("all_occupied", f'{row["height"]}_mm', row["identity"]) if row["height"] else ("empty",)
        for method, answer in evaluate(row, profile).items():
            outcome = "missing" if answer is None else "correct" if answer[0] == row["height"] else "wrong"
            qualified = outcome if answer and answer[1] else "unresolved"
            for group in groups:
                counts[group][method]["forced_" + outcome] += 1
                counts[group][method]["qualified_" + qualified] += 1
    return counts


def report(station_paths, field_paths):
    stations = list(stationary_rows(station_paths))
    groups = sorted({r["group"] for r in stations})
    held_out = {g: fit([r for r in stations if r["group"] != g]) for g in groups}
    profile = fit(stations)
    return dict(station_take_views=len(stations), station_groups=groups, field_runs=[p.stem for p in field_paths],
                profiles=profile,
                held_out_station=count((r, held_out[r["group"]]) for r in stations),
                transfer_field=count((r, profile) for r in field_rows(field_paths)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stationary", type=Path, required=True)
    parser.add_argument("--field", type=Path, nargs="+", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = report(sorted(args.stationary.glob("*/comparison.json")), args.field)
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
