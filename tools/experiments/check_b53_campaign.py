"""Verify the exact B53 package and recount the physical Obstacle campaign."""

import argparse
from collections import Counter
import csv
import gzip
from hashlib import sha256
import io
import json
from math import ceil, isfinite
from pathlib import Path, PurePosixPath
from statistics import median
import tarfile


ROOT = Path(__file__).resolve().parents[2] / "docs/testing/b53"
SECTIONS = ("bottom", "right", "top", "left")
LANES_CM = {"outer_tight": 20, "outer_pass": 40, "center": 50, "inner_pass": 60, "inner_tight": 80}
PLAN_DIRECTION = {"CW": "CLOCK", "CCW": "COUNTER"}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def checked_bytes(path, expected):
    content = path.read_bytes()
    require(sha256(content).hexdigest() == expected, f"{path.name}: fingerprint changed")
    return content


def package_files(folder, receipt):
    blob = checked_bytes(folder / receipt["file"], receipt["sha256"])
    with tarfile.open(fileobj=io.BytesIO(blob), mode="r:gz") as archive:
        files = {}
        for member in archive:
            path = PurePosixPath(member.name)
            require(member.isfile() and not path.is_absolute() and ".." not in path.parts
                    and "\\" not in member.name and member.name not in files,
                    f"Unexpected package member: {member.name}")
            files[member.name] = sha256(archive.extractfile(member).read()).hexdigest()
        manifest = archive.extractfile("combined-manifest.json").read()
    require(files.pop("combined-manifest.json") == receipt["manifest_sha256"],
            "The application manifest differs from the field receipt")
    require(files == json.loads(manifest)["files"], "The application file inventory differs from the manifest")
    return files


def expected_gates(layout, direction):
    # The robot rotates the coordinate frame so that the starting bay lies south.
    rotation = 2 if layout["bay"] == "North" else 0
    expected = {}
    for sign in layout["signs"]:
        section = SECTIONS[(SECTIONS.index(sign["section"]) - rotation) % 4]
        x, y = (3 - sign["x"], 3 - sign["y"]) if rotation else (sign["x"], sign["y"])
        along = x if section in {"bottom", "top"} else y
        seat = round((along - 1) * 100)
        slot = f"{section}_{sign['row']}_{seat}"
        # A modified-height sign calls for the side opposite its visible colour.
        original_red = (sign["visible"] == "R") if sign["height"] == 100 else (sign["visible"] == "G")
        inner = original_red == (direction == "CW")
        expected[slot] = (sign, "inner" if inner else "outer")
    return expected


def match_gates(locks, expected):
    found = {}
    for _, _, section, gate, slot, lane, reason in locks:
        if not slot:
            continue
        require(slot in expected and slot not in found, f"Unexpected or repeated occupied slot: {slot}")
        sign, side = expected[slot]
        locked = LANES_CM[lane]
        match = locked > sign["row"] if side == "inner" else locked < sign["row"]
        found[slot] = dict(section=section, gate=gate, slot=slot, color=sign["visible"],
                           height_mm=sign["height"], row_cm=sign["row"], expected_side=side,
                           locked_lane_cm=locked, matches=match, reason=reason)
    return found


def command_summary(commands, trigger):
    before = len(commands)
    first = next((float(row[0]) - trigger for row in commands if row[2] == "1"
                  and float(row[3] or 0) > .01), None)
    summary = dict(first_forward_s=first, powered_commands=0, timed_powered_commands=0,
                   publication_to_submission_over_60ms=0, max_submission_age_ms=None,
                   lidar_brake_s=0., reverse_recovery_s=0.)
    if first is None:
        return summary
    ages = []
    for index, row in enumerate(commands):
        timestamp, reason, allowed, target, published, submitted, lease, _ = row
        if float(timestamp) - trigger < first:
            continue
        if allowed == "1" and abs(float(target or 0)) > .01:
            summary["powered_commands"] += 1
            if published and submitted:
                age = 1000 * (float(submitted) - float(published))
                if isfinite(age) and age >= 0:
                    ages.append(age)
            if lease:
                require(isfinite(float(lease)), "A motor command has an invalid lease value")
        if index + 1 < before:
            seconds = float(commands[index + 1][0]) - float(timestamp)
            if reason == "collision_lidar_hard_brake":
                summary["lidar_brake_s"] += seconds
            if reason in {"collision_reverse_recovery", "collision_recovery_reverse", "planner_blocked_reverse"}:
                summary["reverse_recovery_s"] += seconds
    summary.update(timed_powered_commands=len(ages), max_submission_age_ms=max(ages, default=None),
                   publication_to_submission_over_60ms=sum(age > 60. for age in ages))
    return summary


def inspect_run(run, member, packages, layouts, packet, archive_root):
    record = json.loads(gzip.decompress(checked_bytes(packet / member["file"], member["sha256"])))
    wrapper = record["archive"]
    receipt = wrapper["pi_receipt"]
    require(run == wrapper["run"] and not receipt["stationary"], f"{run}: unexpected run receipt")
    build = str(member["build"])
    require(receipt["candidate_manifest_sha256"] == packages[build]["manifest_sha256"],
            f"{run}: wrong build attribution")
    settings = record["settings"]
    argv = settings["argv"]
    for argument, expected in (("--race-mode", "auto"), ("--navigation-direction", "auto"),
                               ("--deadman-source", "physical"), ("--competition-start-delay-s", "0.6")):
        require(argv[argv.index(argument) + 1] == expected, f"{run}: unexpected {argument}")
    require(settings["virtual_obstacles"] is None and settings["optical"] == "disabled",
            f"{run}: unexpected virtual scene or optical position input")
    require(settings["kernel_sha256"] == packages[build]["files"]["obstacle-clearance-kernels.so"],
            f"{run}: obstacle kernel differs from the recorded package")
    calibration = "tools/measurement/profiles/competition-obstacle-camera.json"
    require(settings["calibration_sha256"] == packages[build]["files"][calibration],
            f"{run}: obstacle calibration differs from the recorded package")
    if archive_root:
        original = archive_root / f"obstacle-validation-c{build}-20261202" / (run + ".tar.gz")
        with original.open("rb") as stream:
            from hashlib import file_digest
            require(original.stat().st_size == wrapper["archive_bytes"]
                    and file_digest(stream, "sha256").hexdigest() == wrapper["sha256"],
                    f"{run}: original archive differs from the saved receipt")

    layout_id = receipt["layout"]
    direction = next(key for key, value in PLAN_DIRECTION.items() if value == receipt["expected_direction"])
    matching = receipt["detected_direction"] == PLAN_DIRECTION[direction]
    startup = record["startup"]
    clocks = record["clocks"]
    parked_at = clocks.get("race_total_to_parked_s")
    require(receipt["parked"] == (parked_at is not None), f"{run}: parked receipt and clock disagree")
    origin = startup["measurement_start_t"] - .6 if startup["measurement_start_t"] is not None else None
    laps = [clocks.get(name) for name in ("race_lap1_time_s", "race_lap2_time_s", "race_obstacle_lap3_to_stop_s")]
    locks = record["gate_locks"]
    gates = []
    special_seen = None
    if origin is not None:
        require(matching and startup["direction"] == PLAN_DIRECTION[direction],
                f"{run}: classified direction disagrees with the field setup")
    if receipt["parked"]:
        require(origin is not None
                and len(locks) == 12 and len({(row[2], row[3]) for row in locks}) == 12
                and all(lap is not None for lap in laps), f"{run}: incomplete finish evidence")
    if layout_id in layouts and layouts[layout_id]["formal"] and receipt["parked"]:
        expected = expected_gates(layouts[layout_id], direction)
        actual = match_gates(locks, expected)
        require(actual.keys() == expected.keys() and all(row["matches"] for row in actual.values()),
                f"{run}: occupied gate decisions differ from the physical layout card")
        gates = list(actual.values())
        slot, (special, _) = next(item for item in expected.items() if item[1][0]["height"] != 100)
        special_seen = any(hit[1] == slot and hit[2] == special["height"]
                           and hit[3] == {"G": "green", "R": "red"}[special["visible"]]
                           for hit in record["height_events"])
    discovery = clocks["race_navigation_start_t"] - origin + laps[0] if laps[0] is not None else None
    summary = command_summary(record["commands"], origin) if origin is not None else {}
    result = dict(run=run, layout=layout_id, direction=direction, candidate=int(build), parked=receipt["parked"],
                  entered_start_sequence=origin is not None, recorded_lap_splits=sum(lap is not None for lap in laps),
                  detected_direction=receipt["detected_direction"], direction_agrees=matching,
                  gate_locks=len(locks), checked_occupied_gates=len(gates), correct_special_seen=special_seen,
                  discovery_s=discovery, lap2_s=laps[1], lap3_to_stop_s=laps[2],
                  parked_s=parked_at, archive_sha256=wrapper["sha256"], **summary)
    return result, [dict(run=run, candidate=int(build), layout=layout_id, direction=direction, **gate) for gate in gates]


def prepare(packet, archive_root=None):
    index = json.loads((packet / "inventory.json").read_bytes())
    packages = index["packages"]
    for build, receipt in packages.items():
        receipt["files"] = package_files(packet, receipt)
        print(f"Candidate {build}: {len(receipt['files'])} application files match its recorded manifest.")
    layout_set = json.loads(checked_bytes(packet / "layouts.json", index["layouts_sha256"]))
    formal = layout_set["formal_layouts"]
    layouts = {row["number"]: dict(row, formal=row["number"] in formal) for row in layout_set["layouts"]}
    observations = json.loads(checked_bytes(packet / "operator-observations.json", index["operator_observations_sha256"]))
    require(observations.keys() <= index["runs"].keys(), "An operator observation names an unknown run")
    results, gates = [], []
    for run, member in index["runs"].items():
        result, matches = inspect_run(run, member, packages, layouts, packet, archive_root)
        if run in observations:
            require(observations[run]["outcome"] == "operator_stopped"
                    and result["entered_start_sequence"] and not result["parked"],
                    f"{run}: the operator observation conflicts with the original receipt")
            result["outcome"] = "operator_stopped"
        elif result["parked"]:
            result["outcome"] = "park_confirmed"
        elif result["entered_start_sequence"]:
            result["outcome"] = "ended_before_park"
        else:
            result["outcome"] = "did_not_enter_start_sequence"
        results.append(result)
        gates.extend(matches)
    block = [row for row in results if row["layout"] in formal]
    b53 = [row for row in block if row["candidate"] == 53]
    cover = Counter((row["layout"], row["direction"]) for row in b53)
    expected = {(layout, direction): 1 for layout in formal for direction in PLAN_DIRECTION}
    require(cover == expected, "The same-build block must contain one B53 attempt per planned cell")
    require(all(row["direction_agrees"] for row in block), "A classified direction differs from the setup")
    retries = [row for row in block if row["candidate"] != 53]
    unfinished = {(row["layout"], row["direction"]) for row in b53 if not row["parked"]}
    require({(row["layout"], row["direction"]) for row in retries} == unfinished
            and len(retries) == len(unfinished) and all(row["parked"] for row in retries),
            "The retry coverage differs from the same-build block")
    return results, gates, b53, retries


def serialize(rows):
    # A non-arming run may lack the optional command timing fields.
    keys = list(dict.fromkeys(key for row in rows for key in row))
    output = io.StringIO(newline="")
    writer = csv.DictWriter(output, fieldnames=keys, lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    return output.getvalue().encode()


def report_field_campaign(packet, detailed_runs):
    index = json.loads((packet / "inventory.json").read_bytes())
    ledger = checked_bytes(packet / "field-campaign.csv", index["field_campaign_sha256"])
    rows = list(csv.DictReader(io.StringIO(ledger.decode())))
    by_id = {row["run"]: row for row in rows}
    require(len(by_id) == len(rows), "The field ledger contains a duplicate run")
    detailed = {row["run"]: row for row in detailed_runs}
    tracked_candidates = {str(row["candidate"]) for row in detailed_runs}
    require({row["run"] for row in rows if row["stationary"] == "False"
             and row["candidate"] in tracked_candidates} == detailed.keys(),
            "The field ledger and the full Candidate 53 and 55 records differ")
    complete = []
    for row in rows:
        run = row["run"]
        laps = tuple(float(row[field]) for field in ("lap1_s", "lap2_s", "lap3_to_stop_s") if row[field])
        parked_time = float(row["parked_s"]) if row["parked_s"] else None
        parked = row["parked"] == "True"
        if run in detailed:
            original = detailed[run]
            require(row["archive_sha256"] == original["archive_sha256"] and parked == original["parked"]
                    and row["candidate"] == str(original["candidate"]), f"{run}: field ledger differs from the detailed record")
            if parked:
                require(len(laps) == original["recorded_lap_splits"] and parked_time == original["parked_s"],
                        f"{run}: field ledger timing differs from the detailed record")
        if row["stationary"] == "False" and parked and len(laps) == 3 and all(isfinite(x) and x > 0 for x in laps):
            complete.append(row)
    course_finishes = [row for row in complete if row["layout"] != "91"]
    print(f"Full field campaign: {len(course_finishes)} three-lap finishes with parking across "
          f"{len({row['layout'] for row in course_finishes})} layouts; "
          f"{len(complete) - len(course_finishes)} additional finishes on the control layout.")
    counts = Counter(row["candidate"] for row in course_finishes)
    print("Finishes by package: " + ", ".join(f"Candidate {build}: {count}" for build, count in sorted(counts.items())))


def report_control_timing(packet, runs, modified):
    index = json.loads((packet / "inventory.json").read_bytes())
    lease, lead, publication = [], [], []
    modified_by_run = {gate["run"]: gate for gate in modified}
    for row in runs:
        run = row["run"]
        member = index["runs"][run]
        record = json.loads(gzip.decompress(checked_bytes(packet / member["file"], member["sha256"])))
        for sample in record["commands"]:
            if sample[2] == "1" and abs(float(sample[3] or 0)) > .01:
                require(sample[6] != "" and isfinite(float(sample[6])), f"{run}: missing lease sample")
                lease.append(float(sample[6]))
                if sample[4] and sample[5]:
                    publication.append((1000 * (float(sample[5]) - float(sample[4])), float(sample[6])))
        if run in modified_by_run:
            gate = modified_by_run[run]
            slot = gate["slot"]
            observed = {"G": "green", "R": "red"}[gate["color"]]
            detected = min(event[0] for event in record["height_events"]
                           if event[1:4] == [slot, gate["height_mm"], observed])
            locked, = [event[0] for event in record["gate_locks"] if event[4] == slot and event[2] == gate["section"]]
            lead.append(locked - detected)
    raw = checked_bytes(packet / "motor-update-receipts.csv.gz", index["motor_update_receipts_sha256"])
    valid_runs = {row["run"] for row in runs}
    ages, seen = [], set()
    for receipt in csv.DictReader(io.StringIO(gzip.decompress(raw).decode())):
        key = receipt["run"], int(receipt["sequence"])
        age = float(receipt["software_apply_ms"])
        require(key[0] in valid_runs and key[1] > 0 and key not in seen and isfinite(age) and age >= 0
                and receipt["mode"] in {"drive", "drive_brake"} and 0 < abs(float(receipt["duty"])) <= 1,
                f"Invalid motor update receipt: {key}")
        seen.add(key)
        ages.append(age)
    age, remaining = max(publication)
    print(f"Preview to submission: {sum(gap > 60. for gap, _ in publication)}/{len(publication)} above 60 ms; "
          f"{age:.2f} ms maximum, with {remaining:.2f} ms remaining lease at the check for that sample.")
    print(f"Motion-control checks: {len(lease)} powered samples, {sum(x <= 0 for x in lease)} expired leases, "
          f"{min(lease):.2f} ms least remaining at the check.")
    ages.sort()
    print(f"{len(ages)} distinct nonzero-duty motor updates: {ages[ceil(.95 * len(ages)) - 1]:.2f} ms P95, "
          f"{ages[-1]:.2f} ms maximum, from local submission to software completion.")
    print(f"Modified-sign observation to gate lock: {len(lead)} decisions, "
          f"{min(lead):.2f} s minimum, {median(lead):.2f} s median.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive-root", type=Path, help="also verify the original full recording archives")
    parser.add_argument("--export-to", type=Path, help="write recalculated CSV files to this directory")
    args = parser.parse_args()
    results, gates, b53, retries = prepare(ROOT, args.archive_root)
    report_field_campaign(ROOT, results)
    completed = [row for row in b53 if row["parked"]]
    same_build = [row for row in results if row["candidate"] == 53]
    same_build_parks = [row for row in same_build if row["parked"]]
    clockwise = {row["layout"] for row in same_build_parks if row["direction"] == "CW"}
    counterclockwise = {row["layout"] for row in same_build_parks if row["direction"] == "CCW"}
    outcomes = Counter(row["outcome"] for row in same_build)
    for filename, rows in (("runs.csv", results), ("occupied-gates.csv", gates)):
        data = serialize(rows)
        require((ROOT / filename).read_bytes() == data, f"{filename}: table differs from the verified records")
        if args.export_to:
            args.export_to.mkdir(exist_ok=True, parents=True)
            (args.export_to / filename).write_bytes(data)
    checked = sum(row["checked_occupied_gates"] for row in completed)
    finish_times = [row["parked_s"] for row in completed]
    modified = [gate for gate in gates if gate["candidate"] == 53 and gate["height_mm"] != 100]
    require(Counter(gate["run"] for gate in modified) == Counter(row["run"] for row in completed),
            "Every fixed-build finish must include one checked decision at a modified sign")
    print(f"B53 archive: {len(same_build_parks)} parked finishes across "
          f"{len(clockwise | counterclockwise)} layouts in {len(same_build)} powered sessions, "
          f"{sum(row['recorded_lap_splits'] for row in same_build_parks)} lap splits and "
          f"{sum(row['gate_locks'] for row in same_build_parks)} gate locks in the finishes.")
    print(f"Completed in both directions on {len(clockwise & counterclockwise)} layouts.")
    all_finish_times = [row["parked_s"] for row in same_build_parks]
    print(f"B53 correct directions: {sum(row['direction_agrees'] for row in same_build)}/"
          f"{sum(row['entered_start_sequence'] for row in same_build)} entered starts. "
          f"Trigger to parked: median {median(all_finish_times):.2f} s, "
          f"{min(all_finish_times):.2f}–{max(all_finish_times):.2f} s.")
    print(f"Other B53 sessions: {outcomes['operator_stopped']} operator stop, "
          f"{outcomes['ended_before_park']} ended before park, "
          f"{outcomes['did_not_enter_start_sequence']} did not enter the start sequence.")
    print(f"B53 planned block: {len(completed)} parks in {len(b53)} scheduled sessions, "
          f"{sum(row['direction_agrees'] for row in b53)} correct "
          f"directions, {checked} occupied-gate decisions match, {len(completed) * 12} locks across completed starts.")
    print(f"Matching decisions: {len(modified)} at modified signs and {checked - len(modified)} at standard signs.")
    for (height, colour), count in sorted(Counter((gate["height_mm"], gate["color"]) for gate in modified).items()):
        print(f"  {height} mm visible {'green' if colour == 'G' else 'red'}: {count}/{count} correct.")
    report_control_timing(ROOT, same_build, modified)
    print(f"B53 planned block trigger to parked: median {median(finish_times):.2f} s, "
          f"{min(finish_times):.2f}–{max(finish_times):.2f} s.")
    for row in retries:
        print(f"Candidate {row['candidate']} repeat: Layout {row['layout']} {row['direction']}, "
              f"parked in {row['parked_s']:.2f} s.")


if __name__ == "__main__":
    main()
