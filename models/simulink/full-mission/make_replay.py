"""Build an offline viewer from the native model's scored trajectories."""
import argparse
import json
from pathlib import Path
from check_missions import load_trace


def main(results):
    root = Path(__file__).resolve().parent
    cases = json.loads((results/"independent-score.json").read_text(encoding="utf-8"))["cases"]
    for case in cases:
        trace = load_trace(results/case["id"]/"trajectory.csv")
        tick_fields = ["elapsedS","xM","yM","headingRad","speedMps","targetMps","phase",
                       "expired","signRetreat","commandSilence","laps","knownSign"]
        case["trace"] = [[round(float(trace[key][i]),6) for key in tick_fields]
                         for i in range(len(trace["xM"]))]
        case["sign"] = [float(trace[key][0]) for key in ("signXM","signYM")]
    body = json.loads((root/"runtime/src/prod/robot_core/parking_body.json").read_text(encoding="utf-8"))
    page = (root/"replay-template.html").read_text(encoding="utf-8")
    (root/"index.html").write_text(page.replace("__MISSION_DATA__",json.dumps(dict(cases=cases,body=body),
                                                        separators=(",",":"))), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results",type=Path)
    main(parser.parse_args().results)
