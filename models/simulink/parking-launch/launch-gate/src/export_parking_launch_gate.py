"""Export the controller inputs for an offline replay of the first parking launch gate."""

import argparse
from collections import defaultdict
from hashlib import sha256
import json
from pathlib import Path
import tarfile


def verified_sources(workspace, run):
    expected = run["controllerSourceSha256"]
    folder = workspace / "output/measurement" / f"parking-virtual-{run['version']}/package"
    for path in sorted(folder.glob("*.tar")):
        with tarfile.open(path) as archive:
            scripts = {
                Path(member.name).name: archive.extractfile(member).read()
                for member in archive.getmembers()
                if member.isfile() and Path(member.name).name in expected
            }
        if {name: sha256(data).hexdigest() for name, data in scripts.items()} == expected:
            core = scripts["parking_precision_core.py"].decode()
            live = scripts["parking_precision_live.py"].decode()
            parking = scripts["real_bay_parking.py"].decode()
            assert "return self.vx*math.cos(self.h)+self.vy*math.sin(self.h)" in core
            assert "motion>(.012 if self.loaded else .01) and displacement>.0005" in core
            assert "displacement=max(0.,start.x-pose.x)" in live
            assert "duty=approach_drive_duty(loop,cap,pose.forward_speed(),dt,displacement)" in live
            assert "return loop.update(velocity,dt,displacement)" in parking
            assert "displacement>=.002 and otos_speed>=.020" in parking
            return
    raise ValueError(f"Could not verify the archived controller for {run['version']}")


def read_ticks(folder, run):
    file = folder / run["run"] / "samples.jsonl"
    data = file.read_bytes()
    if sha256(data).hexdigest() != run["samplesSha256"]:
        raise ValueError(f"Recorded controller input hash mismatch for {run['run']}")
    by_slot = defaultdict(list)
    for line in data.splitlines():
        row = json.loads(line)
        if row["event"] == "real_bay_approach_sample":
            by_slot[row["cycle"]].append(row)
    return by_slot


def export(workspace, archive, transfer_path):
    transfer_data = transfer_path.read_bytes()
    transfer = json.loads(transfer_data)
    active = {run["run"]: run for run in transfer["runs"] if run["approachCount"]}
    ticks = {}
    for name, run in active.items():
        verified_sources(workspace, run)
        ticks[name] = read_ticks(archive, run)
    attempts = []
    for attempt in transfer["attempts"]:
        rows = ticks[attempt["run"]][attempt["slot"]]
        origin = rows[0]["t"]
        rows = [row for row in rows if row["t"] - origin < 2.20]
        samples = []
        for row, expected in zip(rows, attempt["command"]):
            pose = row["pose"]
            time = row["t"] - origin
            assert [time, row["duty"], pose["x"], pose["y"],
                    int(row["velocity_phase"] == "regulate"), row["restart"]] == expected
            assert row["restart"] == 0 and row["approach_variant"] == attempt["variant"]
            samples.append([time, pose["t"] - origin, pose["x"], pose["h"], pose["vx"], pose["vy"]])
        assert len(samples) == len(attempt["command"]) == len(rows)
        attempts.append(dict(run=attempt["run"], slot=attempt["slot"], variant=attempt["variant"],
                             inputs=samples))
    return dict(schema="carltron-parking-launch-gate-v1",
                transferFixtureSha256=sha256(transfer_data).hexdigest(),
                columns=["tickS", "poseTimestampS", "poseXM", "headingRad", "vxMps", "vyMps"],
                attempts=attempts)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("workspace", "archive", "transfer", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    result = export(args.workspace, args.archive, args.transfer)
    with args.output.open("x", encoding="utf-8", newline="\n") as out:
        out.write(json.dumps(result, separators=(",", ":"), allow_nan=False) + "\n")
