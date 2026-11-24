"""Extract applied duty, native OTOS and optical data from the v59 launch trial."""

import argparse
from hashlib import file_digest
import json
from pathlib import Path

from session import read_records


RUN = "parking-precision-cc212b8e4d32"
WINDOW = (-.25, .83)


def digest(path):
    with path.open("rb") as f:
        return file_digest(f, "sha256").hexdigest()


def extract(run, replay_path):
    receipt_path = run / "campaign.json"
    commands_path = run / "samples.jsonl"
    native = run / "run.native"
    completion_path = native / "completion.json"
    manifest_path = replay_path.with_name("manifest.json")
    manifest = json.loads(manifest_path.read_bytes())
    receipt = json.loads(receipt_path.read_bytes())
    replay = json.loads(replay_path.read_bytes())
    if (receipt["label"] != RUN or replay["run_id"] != RUN or manifest["id"] != RUN
            or manifest["files"]["replay.json"] != digest(replay_path)
            or manifest["robot_source_hashes"]["campaign.json"] != digest(receipt_path)):
        raise ValueError("Mismatched archive identity or checksum")
    completion = json.loads(completion_path.read_bytes())
    inputs = [receipt_path, commands_path, completion_path, manifest_path, replay_path]

    def stream(name):
        for chunk in completion["results"][name]["chunks"]:
            path = native / chunk
            inputs.append(path)
            with path.open("rb") as source:
                yield from read_records(source)

    otos = []
    for record, _ in stream("otos"):
        r = record["metadata"]
        otos.append([r["pose_t"], *r["position_m_deg"], *r["velocity_mps_dps"][:2]])

    pwm = []
    channels = {"pwm2": {}, "pwm3": {}}
    events = []
    for _, event in stream("events"):
        row = json.loads(event)
        if row["kind"] == "existing_pwm_write":
            events.append(row)
    for event in sorted(events, key=lambda row: row["completed_ns"]):
        channel, field = event["path"].split("/")[-2:]
        if channel not in channels or field not in ("duty_cycle", "period"):
            continue
        channels[channel][field] = int(event["value"])
        if not all("duty_cycle" in c and "period" in c for c in channels.values()):
            continue
        reverse, forward = [c["duty_cycle"] / c["period"] for c in channels.values()]
        assert 0 <= reverse <= 1 and 0 <= forward <= 1
        # In forward Drive/Brake the forward channel is high and the other
        # channel is complementary. Treat other channel states as zero here.
        effort = 1 - reverse if forward == 1 else 0
        if not pwm or effort != pwm[-1][1]:
            pwm.append([event["completed_ns"] / 1e9, effort])

    starts = {}
    with commands_path.open(encoding="utf-8") as source:
        for line in source:
            row = json.loads(line)
            if row["event"] == "real_bay_approach_sample":
                starts.setdefault(row["cycle"], row["t"])
    camera, = (x for x in replay["cameras"] if x["id"] == 2)
    optical = [[replay["start_robot_t"] + f["time"], *f["xy"]]
               for f in camera["pose_frames"] if f.get("xy") is not None]
    cases = []
    for attempt in receipt["real_bay_attempts"]:
        cycle = attempt["index"]
        if cycle == 0:
            continue
        t = starts[cycle]
        stage = receipt["setup"]["real_bay_cases"][cycle-1]["staging_offset_m"]
        lane, = (p for p in attempt["phases"] if p["phase"] == "competition_lane_stop")
        def slice_rows(rows):
            return [[line[0]-t,*line[1:]] for line in rows if t+WINDOW[0] <= line[0] <= t+WINDOW[1]]
        cases.append(dict(cycle=cycle, variant=attempt["approach_variant"],
                          stagingOffsetM=stage, otos=slice_rows(otos), applied=slice_rows(pwm),
                          optical=slice_rows(optical), lane=[lane["target"][key] for key in ("x", "y", "h")],
                          settled=[lane["end"][key] for key in ("x", "y")],
                          bayMouthClearanceM=attempt["optical_final_clearances_m"]["mouth_m"],
                          completed=attempt["complete"], contained=attempt["contained"]))
    assert [r["cycle"] for r in cases] == list(range(1, 7))
    assert [r["cycle"] for r in cases if r["variant"] == "motion_launch"] == [1, 6]
    return dict(run=RUN, cases=cases, batteryLabel=receipt["battery_label"], camera=2,
                timing=replay["timing_note"], plannerSourceSha256=receipt["setup"]["runtime_source_sha256"]["parking_precision_live.py"],
                sourceSha256={p.name: digest(p) for p in inputs})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("run", "replay", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    data = extract(args.run, args.replay)
    with args.output.open("x", encoding="utf-8", newline="\n") as f:
        f.write(json.dumps(data, separators=(",", ":"), allow_nan=False) + "\n")
