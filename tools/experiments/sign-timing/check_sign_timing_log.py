"""Verify a complete obstacle timing trace and link recorded votes to their inputs."""

import argparse
import json
from pathlib import Path


def scan_key(scan):
    return (scan["startS"], scan["midpointS"], scan["endS"], scan["timestampSource"])


def clock_bounds(upper, lower):
    offsets = []
    for bracket in (upper, lower):
        if bracket["boottimeNs"] is None:
            return None
        boot = bracket["boottimeNs"]
        before, after = bracket["monotonicBeforeNs"], bracket["monotonicAfterNs"]
        if before > after:
            raise ValueError("Invalid clock bracket")
        offsets.append((boot - after, boot - before))
    lo = max(item[0] for item in offsets)
    hi = min(item[1] for item in offsets)
    return [lo, hi] if lo <= hi else None


def examine(events):
    if (len(events) < 2 or events[0].get("format") != "carltron-sign-timing-v1"
            or events[0].get("kind") != "start" or events[-1].get("kind") != "end"):
        raise ValueError("Missing trace header or clean termination")
    header, footer = events[0], events[-1]
    rows = events[1:-1]
    if (footer["eventsDropped"] or footer["eventsOffered"] != len(rows)
            or any(event["sequence"] != i for i, event in enumerate(rows, 1))):
        raise ValueError("Trace sequence gaps or dropped events")
    bounds = clock_bounds(header["clock"], footer["clock"])
    snapshots = {(scan_key(row["scan"]), row["availableS"]): row
                 for row in rows if row["kind"] == "scan_snapshot"}
    scans = {scan_key(row["scan"]) for row in snapshots.values()}
    camera = {}
    for row in rows:
        if row["kind"] != "camera_result" or not row["measurementId"]:
            continue
        measurement_id = row["measurementId"]
        if measurement_id in camera:
            raise ValueError(f"Duplicate camera result {measurement_id}")
        camera[measurement_id] = row
    confirmed, unresolved, tick_count = [], 0, 0
    for tick in rows:
        if tick["kind"] != "planner_tick":
            continue
        tick_count += 1
        snapshot = tick["runtimeScan"]
        if snapshot is not None:
            key = scan_key(snapshot), snapshot["availableS"]
            if key not in snapshots or snapshot["availableS"] > tick["startedS"]:
                raise ValueError(f"Invalid obstacle snapshot on tick {tick['sequence']}")
        detail = tick["confirmation"]
        if detail is None:
            continue
        consumed_at = detail["evaluatedS"]
        if consumed_at < tick["startedS"]:
            raise ValueError(f"Confirmation predates its planner tick {tick['sequence']}")
        if not (tick["decisionSource"] or tick["committedColour"]):
            unresolved += 1
            continue
        vote_ids = detail["decisionVoteIds"]
        if len(set(vote_ids)) != len(vote_ids):
            raise ValueError(f"Duplicate vote IDs on tick {tick['sequence']}")
        votes = []
        for measurement_id in vote_ids:
            row = camera.get(measurement_id)
            if row is None or not row["isMeasurement"] or row["slot"] != tick["slot"]:
                votes.append({"measurementId": measurement_id, "status": "missing_camera_input"})
                continue
            request, result, drained = row["requestS"], row["resultReadyS"], row["drainedS"]
            if request is None or result is None or not request <= result <= drained <= consumed_at:
                raise ValueError(f"Invalid camera chronology for {measurement_id}")
            source = row["requestScan"]
            frame_age = None
            if bounds is not None and row["exposureBoottimeNs"] is not None:
                delta = round(consumed_at*1e9) - row["exposureBoottimeNs"]
                frame_age = [(delta+offset)/1e6 for offset in bounds]
            votes.append({
                "measurementId": measurement_id, "label": row["label"], "requestScan": source,
                "requestScanWitnessed": source is not None and scan_key(source) in scans,
                "resultToPlannerMs": 1000*(consumed_at-result), "cameraTimestampAgeMsBounds": frame_age,
            })
        confirmed.append({"tick": tick["sequence"], "slot": tick["slot"], "evaluatedS": consumed_at,
                          "decisionSource": tick["decisionSource"], "committedColour": tick["committedColour"],
                          "runtimeScan": snapshot, "votes": votes})
    return {
        "schema": "carltron-sign-timing-audit-v1", "clockOffsetNsBounds": bounds,
        "cameraResults": len(camera), "scanSnapshots": len(snapshots), "plannerTicks": tick_count,
        "unresolvedEvaluations": unresolved, "decisions": confirmed,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    rows = [json.loads(line) for line in args.trace.read_text(encoding="utf-8").splitlines()]
    report = examine(rows)
    summary = json.dumps(report, indent=2, allow_nan=False) + "\n"
    if args.output is None:
        print(summary, end="")
    else:
        args.output.write_text(summary, encoding="utf-8")


if __name__ == "__main__":
    main()
