"""Recalculate field timing and the mounting-height comparison without a robot."""

import argparse
import csv
import hashlib
import json
from bisect import bisect_right
from pathlib import Path
from statistics import median
from types import SimpleNamespace


ROOT = Path(__file__).resolve().parent


def rows(name):
    with (ROOT / name).open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def first_displacement_rest(fixture, creep_mps=0.0, omit_samples=False):
    from source.competition_parking import stationary_otos_window

    poses = []
    for i, (t, x, y, h, vx, vy, vh, status) in enumerate(fixture["samples"]):
        if omit_samples and i % 10 >= 5:
            continue
        x += creep_mps * (t - fixture["brake_request_t"])
        poses.append(SimpleNamespace(t=t, x=x, y=y, h=h, vx=vx, vy=vy, vh=vh, otos_status_raw=status))
    times = [p.t for p in poses]
    for now in fixture["ticks"]:
        end = bisect_right(times, now)
        if end:
            start = max(0, bisect_right(times, times[end - 1] - 0.120) - 1)
            if stationary_otos_window(poses[start:end], fixture["confirmed_brake_t"], now):
                return now - fixture["brake_request_t"]
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--control-only', action='store_true', help='skip the floor-sensor height comparison')
    args = parser.parse_args()
    record = json.loads((ROOT / "record.json").read_bytes())
    hashes = dict(record["files_sha256"])
    for name, info in record["source_modules"].items():
        hashes["source/" + name] = info["source_sha256"]
    for name, expected in hashes.items():
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != expected:
            raise ValueError(f"Changed input: {name}")

    commands = rows("commands.csv")
    allowed = [row for row in commands if row["actuation_allowed"] == "1"]
    start = next(float(row["t"]) for row in allowed if float(row["target_mps"] or 0))
    for state in ("lap_stop", "parking_entry", "parked"):
        first = next(float(row["t"]) for row in commands if row["parking_state"] == state)
        print(f"{state}: {first - start:.2f} s")
    oldest = max(float(row["mission_transfer_age_ms"]) for row in allowed)
    expired = sum(row["reason"] == "mission_command_expired" for row in commands)
    margin = record["watchdog_limit_ms"] - oldest
    print(f"{len(allowed)} authorized ticks; {expired} expiry ticks; "
          f"oldest command {oldest:.1f} ms; margin {margin:.1f} ms")

    fixture = json.loads((ROOT / "b5c4d-rest.json").read_bytes())
    rest = first_displacement_rest(fixture)
    if rest is None or first_displacement_rest(fixture, creep_mps=0.020) is not None:
        raise ValueError("Parking displacement check differs under recorded rest or injected creep")
    if first_displacement_rest(fixture, omit_samples=True) is not None:
        raise ValueError("Parking displacement check accepted a gap in the sensor samples")
    print(f"b5c4d recorded stop: {rest:.3f} s to displacement check; creep and missing samples held")

    if args.control_only:
        return
    windows = rows("height-windows.csv")
    arms = [(18, {2, 3}), (20, {2, 3}), (20, {1, 2, 3, 4}), (27, {1, 2, 3, 4})]
    for height, blocks in arms:
        arm = [r for r in windows if int(r["height_mm"]) == height and int(r["block"]) in blocks]
        block_label = ",".join(map(str, sorted(blocks)))
        for lo, hi in ((0.95, 1.35), (1.55, 1.75), (1.95, 2.15)):
            band = [r for r in arm if lo <= float(r["achieved_speed_mps"]) < hi]
            if not band:
                continue
            misses = sum(r["robust_under80"] == "True" for r in band)
            ratio = 100 * median(float(r["travel_ratio"]) for r in band)
            print(f"{height} mm, blocks {block_label}, {lo}–{hi} m/s: {misses}/{len(band)} severe, "
                  f"median travel {ratio:.1f}%")


if __name__ == "__main__":
    main()
