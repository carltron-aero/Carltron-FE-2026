"""Recount synchronized low-turn OTOS speed comparisons from two field drives."""

import csv
import gzip
import statistics
from pathlib import Path


DATA = Path(__file__).resolve().parents[2] / "docs/testing/otos-pair"
SPEED_BANDS = ((.2, .5), (.5, .9), (.9, 1.1), (1.1, float("inf")))
MAX_PAIR_GAP_MS = 8
MAX_YAW_DPS = 20


def describe(record, name):
    with gzip.open(record, "rt", encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    for lower, upper in SPEED_BANDS:
        ratios = [
            float(row["secondary_mps"]) / float(row["primary_mps"])
            for row in rows
            if lower <= float(row["primary_mps"]) < upper
            and abs(float(row["pair_gap_ms"])) <= MAX_PAIR_GAP_MS
            and max(abs(float(row[key])) for key in ("primary_yaw_dps", "secondary_yaw_dps")) <= MAX_YAW_DPS
        ]
        if ratios:
            low = sum(ratio < .5 for ratio in ratios)
            print(f"{name} {lower:.1f}–{upper:.1f} m/s: {len(ratios)} samples, "
                  f"median ratio {statistics.median(ratios):.3f}, below half {low}/{len(ratios)}")


if __name__ == "__main__":
    for direction in ("CW", "CCW"):
        describe(DATA / f"{direction.lower()}.csv.gz", direction)
