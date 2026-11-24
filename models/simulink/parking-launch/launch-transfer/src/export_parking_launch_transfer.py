"""Decode the recorded camera windows and keep all trials in the later launch block."""

import argparse
from collections import defaultdict
from hashlib import file_digest, sha256
import json
from pathlib import Path
import tarfile

from review_mounting_sweep import clock_mapping, track_frames


RUNS = [
    ("v73", "05f882fe50bb"),
    ("v74", "bc18c064501a"),
    ("v75", "7b754a955bb9"),
    ("v76", "ab196e507637"),
]


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    with path.open("rb") as f:
        return file_digest(f, "sha256").hexdigest()


def lines(path):
    with path.open(encoding="utf-8") as f:
        return [json.loads(line) for line in f]


def setting_sources(workspace, version, receipt):
    package = workspace / f"output/measurement/parking-virtual-{version}/package"
    names = ["parking_precision_core.py", "real_bay_parking.py", "parking_precision_live.py"]
    hashes = receipt["setup"]["runtime_source_sha256"]
    for path in sorted(package.glob("*.tar")):
        with tarfile.open(path, "r") as archive:
            scripts = {}
            for member in archive.getmembers():
                short = Path(member.name).name
                if member.isfile() and short in names:
                    scripts[short] = archive.extractfile(member).read()
        if all(name in scripts and sha256(scripts[name]).hexdigest()==hashes[name] for name in names):
            core = scripts["parking_precision_core.py"].decode()
            parking = scripts["real_bay_parking.py"].decode()
            live = scripts["parking_precision_live.py"].decode()
            assert "threshold=.47 if self.mode=='coast' else .06" in core
            assert "slew=.30 if self.last_output<threshold else .10 if self.loaded else .06" in core
            assert "APPROACH_LAUNCH_DUTY_SLEW = .26" in parking
            assert "acquisition_slew=APPROACH_LAUNCH_DUTY_SLEW if motion_launch else None" in live
            return {name: hashes[name] for name in names}
    raise ValueError(f"No matching launch-control package found for {version}")


def export(workspace, archive, cameras, scratch):
    path = archive / "api-v70/calibration-frozen.json"
    mount_path = workspace / "tools/tracking/profiles/external-camera-mounts-20261005.json"
    calibration = read(path)
    calibration_id = sha(path)
    mount, = (m for m in read(mount_path)["cameras"] if m["physical_camera"] == 2)
    runs = []
    attempts = []
    plan = None
    checked = {}
    for version, suffix in RUNS:
        run = "parking-precision-" + suffix
        folder = archive / "robot-runs" / run
        campaign_path = folder / "campaign.json"
        receipt = read(campaign_path)
        assert receipt["label"] == run and receipt["setup"]["real_bay_matched_launch_study"]
        planned = [
            dict(slot=i, pair=c["launch_pair"], laneCm=c["lane_cm"], variant=c["approach_variant"])
            for i,c in enumerate(receipt["setup"]["real_bay_cases"],1)
        ]
        if plan is None:
            plan = planned
        else:
            previous = receipt["continued_measurements"]
            assert previous["source_sha256"] == checked[previous["source_campaign"]]
            assert plan == planned
        campaign_hash = sha(campaign_path)
        checked[run] = campaign_hash
        phases = [x for x in receipt.get("real_bay_attempts", []) if x["index"]]
        info = dict(run=run, version=version, campaignSha256=campaign_hash,
                    error=receipt.get("error"), reportedBatteryLabel=receipt["battery_label"],
                    approachCount=len(phases))
        runs.append(info)
        if not phases:
            continue
        info["controllerSourceSha256"] = setting_sources(workspace,version,receipt)
        logs = folder / "run.advanced.jsonl"
        samples = folder / "samples.jsonl"
        events = lines(logs)
        assert calibration_id in {e.get("response",{}).get("calibration_id") for e in events}
        clock_offset_ns, bracket = clock_mapping(events)
        info.update(advancedLogSha256=sha(logs),samplesSha256=sha(samples),clockHalfBracketMs=bracket)
        by_cycle = defaultdict(list)
        for row in lines(samples):
            if row["event"]=="real_bay_approach_sample":
                by_cycle[row["cycle"]].append(row)
        segment, = sorted((cameras/run).glob("segment-*"))
        assert segment.is_dir()
        info["camera2FrameJournalSha256"] = sha(segment/"camera-2-frames.jsonl")
        info["captureManifestSha256"] = sha(segment/"capture-manifest.json")
        for outcome in phases:
            cycle = outcome["index"]
            reference = plan[cycle-1]
            assert reference["variant"]==outcome["approach_variant"]
            section = by_cycle[cycle]
            first = section[0]
            start = first["t"]
            out = scratch/run/str(cycle)
            out.mkdir(parents=True,exist_ok=True)
            detected, quality = track_frames(segment,calibration,mount,clock_offset_ns,start,start+1.35,out)
            optical = [[r["approximate_robot_time_s"]-start,*r["position_mm"]]
                       for r in detected if r["valid"] and -.32 < r["approximate_robot_time_s"]-start < 2.20]
            command = [[r["t"]-start,r["duty"],r["pose"]["x"],r["pose"]["y"],
                        1 if r["velocity_phase"]=="regulate" else 0,r["restart"]]
                       for r in section if r["t"]-start < 2.20]
            target = next(p["target"] for p in outcome["phases"] if p["phase"]=="competition_lane_stop")
            assert len(optical)>40 and len(command)>40
            attempts.append(dict(**reference,run=run,version=version,initialHeadingRad=first["pose"]["h"],
                                 laneHeadingRad=target["h"], optical=optical,command=command,
                                 completed=bool(outcome.get("complete")), contained=outcome.get("contained"),
                                 parkingTurnCompleted=outcome.get("parking_turn_complete"),
                                 phaseOutcomes=[dict(phase=p["phase"],reason=p.get("reason")) for p in outcome["phases"]],
                                 fixedMarkerChecks=quality["fixed_reference_checks"],
                                 savedDetectionsSha256=sha(out/"optical-frame-detections.jsonl")))
    return dict(runs=runs, attempts=attempts, plan=plan,calibrationSha256=calibration_id,
                opticalMountSha256=sha(mount_path),policy=dict(legacyEarlySlew=.30,legacySlowSlew=.06,
                legacyTransitionDuty=.06,preloadSlew=.26), pipelineCorrectionMs=120)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("workspace","archive","cameras","scratch","output"):
        parser.add_argument(name,type=Path)
    args = parser.parse_args()
    result = export(args.workspace,args.archive,args.cameras,args.scratch)
    with args.output.open("x",encoding="utf-8",newline="\n") as out:
        out.write(json.dumps(result,separators=(",",":"),allow_nan=False)+"\n")
