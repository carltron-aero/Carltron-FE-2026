"""Recount the recorded short-sign decisions on two physical Obstacle layouts."""

import argparse
import gzip
import json
from pathlib import Path

from check_b53_campaign import ROOT, checked_bytes, expected_gates, inspect_run, match_gates, package_files, require


PAIRS = (
    ("03", "CW", "right_40_100", "right_60_100", "03-CW.3qBY06", "03-CW.Y6OUan"),
    ("11", "CCW", "top_40_100", "top_60_100", "11-CCW.ludN8f", "11-CCW.PbJYYm"),
)


def load_run(inventory, suffix, build, packages, layouts, archive_root):
    run, = (name for name in inventory if name.endswith(suffix))
    member = inventory[run]
    require(member["build"] == build, f"{run}: unexpected candidate")
    inspect_run(run, member, packages, layouts, ROOT, archive_root)
    blob = checked_bytes(ROOT / member["file"], member["sha256"])
    return json.loads(gzip.decompress(blob))


def compare(pair, inventory, packages, layouts, archive_root):
    layout, direction, winner, other, original_suffix, repeat_suffix = pair
    original = load_run(inventory, original_suffix, 53, packages, layouts, archive_root)
    repeat = load_run(inventory, repeat_suffix, 55, packages, layouts, archive_root)
    for run in (original, repeat):
        receipt = run["archive"]["pi_receipt"]
        require(receipt["layout"] == layout and receipt["expected_direction"] == ("CLOCK" if direction == "CW" else "COUNTER"),
                f"Layout {layout}: field case differs from the planned pair")
        reported = {row[1] for row in run["height_events"] if row[2:4] == [50, "green"]}
        require({winner, other} <= reported, f"Layout {layout}: both detections must precede the comparison")

    expected = expected_gates(layouts[layout], direction)
    require(other not in expected and expected[winner][0]["height"] == 50 and expected[winner][0]["original"] == "R",
            f"Layout {layout}: physical sign card does not identify the expected seat")
    require(not original["archive"]["pi_receipt"]["parked"], f"Layout {layout}: unexpected baseline park")
    require(not any(row[1] in (winner, other) and row[4] for row in original["height_events"]),
            f"Layout {layout}: original trace contains a seat selection")
    require(not any(row[4] in (winner, other) for row in original["gate_locks"]),
            f"Layout {layout}: original locked the contested gate")
    old_hold = next(float(row[0]) for row in original["commands"] if row[1] == "discovery_close_sign")
    baseline_origin = original["startup"]["measurement_start_t"] - .6

    require(repeat["archive"]["pi_receipt"]["parked"], f"Layout {layout}: expected a park on the repeat")
    choice, = (row[0] for row in repeat["height_events"] if row[1] == winner and row[4] == [other, "green"])
    for seat in (winner, other):
        require(any(row[0] < choice and row[1] == seat and row[2:4] == [50, "green"]
                    for row in repeat["height_events"]), f"Layout {layout}: missing pre-decision detection at {seat}")
    lock, = (row for row in repeat["gate_locks"] if row[4] == winner)
    matched = match_gates([lock], expected)[winner]
    require(matched["matches"] and matched["reason"] == "red" and lock[0] > choice,
            f"Layout {layout}: lane or time disagrees with the physical sign card")
    repeat_origin = repeat["startup"]["measurement_start_t"] - .6
    parked = repeat["clocks"]["race_total_to_parked_s"]
    print(f"Layout {layout} {direction}: C53 close-sign hold at {old_hold - baseline_origin:.2f} s. "
          f"C55 selected {matched['row_cm']} cm at {choice - repeat_origin:.2f} s, "
          f"locked the required {matched['locked_lane_cm']} cm lane {lock[0] - choice:.2f} s later, "
          f"and confirmed park at {parked:.2f} s.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive-root", type=Path, help="also check the four original recording hashes")
    options = parser.parse_args()
    index = json.loads((ROOT / "inventory.json").read_bytes())
    packages = index["packages"]
    for package in packages.values():
        package["files"] = package_files(ROOT, package)
    layouts = json.loads(checked_bytes(ROOT / "layouts.json", index["layouts_sha256"]))
    by_number = {row["number"]: dict(row, formal=row["number"] in layouts["formal_layouts"])
                 for row in layouts["layouts"]}
    for pair in PAIRS:
        compare(pair, index["runs"], packages, by_number, options.archive_root)


if __name__ == "__main__":
    main()
