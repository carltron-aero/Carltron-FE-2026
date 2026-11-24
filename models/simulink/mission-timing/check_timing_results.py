"""Independently verify the Simulink results against the supplied field ticks."""
import argparse
import csv
from collections import Counter
from pathlib import Path


def records(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def classify(age):
    return -1 if age is None else (sum(age >= limit for limit in (200, 300)))


def check(fixture, results):
    rows = records(fixture)
    simulated = records(results / "timing-predictions.csv")
    assert len(rows) == len(simulated)
    score = {}
    for original, predicted in zip(rows, simulated):
        assert original["run"] == predicted["run"]
        assert abs(float(original["elapsedS"]) - float(predicted["elapsedS"])) < 1e-10
        age = float(original["mapAgeMs"]) if original["mapAgeMs"] else None
        expiry = bool(original["snapshotAgeMs"]) and float(original["snapshotAgeMs"]) >= 60
        forecast = [classify(age), classify(None if age is None else max(0, age - 34)),
                    classify(None if age is None else age + 100), int(expiry)]
        columns = ("nativeAge", "stamp34msLate", "delay100ms", "snapshotAtLeast60ms")
        assert [int(predicted[column]) for column in columns] == forecast
        summary = score.setdefault(original["run"], Counter())
        summary["missionSnapshotCrossings"] += int(expiry)
        if not int(original["lap"]):
            continue
        if age is not None:
            assert int(original["loggedCoastRequest"]) == (forecast[0] == 1)
        summary.update(lapTicks=1, observedMapAges=int(age is not None),
                       mapCoast=int(forecast[0] == 1), mapBrake=int(forecast[0] == 2),
                       lateCoast=int(forecast[1] == 1), lateBrake=int(forecast[1] == 2),
                       delayCoast=int(forecast[2] == 1), delayBrake=int(forecast[2] == 2),
                       lapSnapshotCrossings=int(expiry),
                       loggedLapBrakeTicks=int(original["appliedMode"] == "brake"))
    for row in records(results / "timing-summary.csv"):
        run = row.pop("run")
        assert {key: int(value) for key, value in row.items()} == dict(score.pop(run))
    assert not score
    print(f"Verified {len(rows):,} recorded ticks and both lap summaries.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", type=Path)
    args = parser.parse_args()
    check(Path(__file__).with_name("timing.csv"), args.results)
