"""Independently check the archived endpoints and native Simulink results."""

import argparse
import json
import math
from pathlib import Path
from statistics import median


def endpoint(radius, turn, forward=0.0, left=0.0):
    signed = math.copysign(radius, turn)
    return [forward - signed * math.sin(turn), left + signed * (math.cos(turn) - 1)]


def verify(study):
    fixture = json.loads((study / "data/arc-geometry-fixture.json").read_bytes())
    results = json.loads((study / "results/arc-geometry-results.json").read_bytes())
    geometry = fixture["geometry"]
    samples = {(r["campaign"], r["trial"]): r for r in fixture["observations"]}
    outcomes = {(r["campaign"], r["trial"]): r for r in results["rows"]}
    assert len(samples) == len(outcomes) == results["endpoints"] == len(fixture["observations"])
    assert samples.keys() == outcomes.keys()
    fixed_index = geometry["commandMagnitudes"].index(geometry["fixedCommand"])

    def agree(a, b, tolerance=1e-8):
        assert math.isclose(a, b, abs_tol=tolerance, rel_tol=0), (a, b)

    for key, row in samples.items():
        got = outcomes[key]
        direction = geometry["negative" if row["steering"] < 0 else "positive"]
        bias = direction["biasM"]
        turn = row["turnRad"]
        options = [endpoint(rr, turn, *bias) for rr in direction["radiiM"]]
        costs = [math.dist(p, row["goalM"]) for p in options]
        selected = geometry["commandMagnitudes"].index(abs(row["steering"]))
        nominal = endpoint(geometry["nominalRadiusM"], turn)
        uncorrected = endpoint(row["physicalRadiusM"], turn)
        if row["policy"] == "select":
            agree(costs[selected], min(costs))
        for a, b, c in zip(costs, row["loggedCostsM"], got["allCostsMm"], strict=True):
            agree(a, b)
            agree(1000 * a, c)
        measured = row["measuredEndpointM"]
        agree(math.dist(options[selected], row["loggedForecastM"]), 0)
        agree(math.dist(options[selected], got["predictedEndpointM"]), 0)
        agree(1000 * math.dist(nominal, measured), got["symmetricForecastErrorMm"])
        agree(1000 * math.dist(uncorrected, measured), got["radiusOnlyForecastErrorMm"])
        agree(1000 * math.dist(options[selected], measured), got["calibratedForecastErrorMm"])
        agree(1000 * math.dist(row["goalM"], measured), got["actualTargetErrorMm"])
        agree(1000 * (costs[fixed_index] - costs[selected]), got["predictedGainMm"])

    for campaign in results["campaigns"]:
        scored = [row for row in outcomes.values() if row["campaign"] == campaign["name"]]
        assert len(scored) == campaign["endpoints"]
        for prefix in ("symmetric", "radiusOnly", "calibrated"):
            agree(median(row[f"{prefix}ForecastErrorMm"] for row in scored),
                  campaign[f"{prefix}MedianMm"])

    seen = set()
    physical_gains = []
    for pair in results["pairs"]:
        fixed_key = pair["campaign"], pair["baselineTrial"]
        selected_key = pair["campaign"], pair["selectionTrial"]
        assert fixed_key not in seen and selected_key not in seen
        seen.update((fixed_key, selected_key))
        a, b = samples[fixed_key], samples[selected_key]
        candidate = outcomes[selected_key]
        assert a["policy"] == "fixed" and b["policy"] == "select"
        assert a["scenario"] == b["scenario"] and a["repeat"] == b["repeat"]
        assert math.copysign(1, a["steering"]) == math.copysign(1, b["steering"]) == pair["sign"]
        agree(math.dist(a["goalM"], b["goalM"]), 0)
        agree(outcomes[fixed_key]["actualTargetErrorMm"], pair["fixedErrorMm"])
        agree(candidate["actualTargetErrorMm"], pair["selectedErrorMm"])
        actual = pair["fixedErrorMm"] - pair["selectedErrorMm"]
        agree(actual, pair["observedGainMm"])
        agree(candidate["predictedGainMm"], pair["predictedGainMm"])
        physical_gains.append(actual)
    assert sum(x > 0 for x in physical_gains) == results["pairsImproved"]
    agree(median(physical_gains), results["medianObservedGainMm"])
    agree(median(pair["predictedGainMm"] for pair in results["pairs"]), results["medianPredictedGainMm"])
    assert seen == {key for key, row in samples.items() if row["scenario"] != "midpoint"}
    assert results["interrupted"] == fixture["interrupted"]
    assert results["candidateCostsChecked"] == 5 * len(samples)
    print(f"Verified {len(samples)} endpoints, {len(seen)//2} matched pairs, "
          f"and {len(results['interrupted'])} interrupted attempt records.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    verify(parser.parse_args().study)
