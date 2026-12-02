"""Add RGB upper-edge and background geometry to the approach replay."""

import argparse
import json
from pathlib import Path

from replay_approach_evidence import ANALYSIS, CALIBRATION, Recording, cv2


def edge_observations(run, approach):
    target = approach["target"]
    if target not in run.targets:
        return []
    observations = []
    for row in approach["rgb"]:
        original = row["floor"]
        status = original.get("height_status")
        if status not in ("candidate", "colour_reappears"):
            continue
        details = run.floor_rgb(row["frame"]-1, target)
        if "edge_range_m" not in details:
            continue
        keys = ("colour", "height_class", "span_class", "top_mm", "edge_range_m", "background_range_m",
                "width_px", "width_mm", "offset_mm", "floor_contrast", "colour_score",
                "separated_edge_mm", "separated_edge_class", "gap_end_mm", "gap_width_px", "gap_background_pct")
        observations.append({"t": row["t"], "frame": row["frame"], **{key: details[key] for key in keys if key in details}})
    return observations


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive-root", type=Path, required=True)
    parser.add_argument("--features", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("runs", nargs="*", help="Optional archive name suffixes")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cv2.setNumThreads(1)
    for path in sorted(args.features.glob("*.json")):
        if path.stem.endswith(".plane") or (args.runs and not path.stem.endswith(tuple(args.runs))):
            continue
        run = Recording(args.archive_root/path.stem, ANALYSIS, CALIBRATION, depth_lag_ms=60., rgb_projection="aligned")
        rows = [dict(target=row["target"], lap=row["lap"], edges=edge_observations(run, row))
                for row in json.loads(path.read_bytes())]
        dest = args.output/path.name
        temporary = dest.with_suffix(".tmp")
        temporary.write_text(json.dumps(rows, allow_nan=False, separators=(",", ":")), encoding="utf-8")
        temporary.replace(dest)
        print(path.stem, sum(len(row["edges"]) for row in rows), flush=True)


if __name__ == "__main__":
    main()
