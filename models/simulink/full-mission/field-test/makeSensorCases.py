"""Generate reproducible full-mission sensor scenarios and matched camera faults."""
import argparse
import json
from pathlib import Path
from makeCourseCases import cases


def sensor_cases():
    for number, layout in enumerate(cases()):
        seed = layout["seed"]
        yield dict(layout, id=f"sensor-{seed}", sensorCourse=True, observer="competition-ring",
                   odometryScale=[1.012, .990, 1.017][number % 3],
                   gyroBiasDegS=[.6, -.7, .8][number % 3],
                   lidarLatencyS=[.05, .06, .07][number % 3], scanNoiseM=.003, dropBeamFraction=.015)


def comparisons():
    base = next(c for c in sensor_cases() if c["color"] == "RED" and c["direction"] == "COUNTER")
    yield dict(base,id="mission-visible")
    yield dict(base,id="mission-outage-original",blindWindow=[4,14])
    yield dict(base,id="mission-outage-evidence",blindWindow=[4,14],requireColourEvidence=True)


def ablation():
    clear=next(comparisons())
    yield dict(clear,id="mission-odometry-only",disableWallUpdates=True,stopAtContact=True)

def alignment():
    clear=next(comparisons())
    for suffix,offset,yaw in (("small",.010,.65),("medium",.022,1.3),("large",.038,2.2)):
        yield dict(clear,id=f"alignment-{suffix}",rangeOffsetM=offset,sensorYawOffsetDeg=yaw,stopAtContact=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("destination",type=Path)
    modes=p.add_mutually_exclusive_group()
    modes.add_argument("--comparison",action="store_true")
    modes.add_argument("--ablation",action="store_true")
    modes.add_argument("--alignment",action="store_true")
    a=p.parse_args()
    if a.comparison: selected=comparisons()
    elif a.ablation: selected=ablation()
    elif a.alignment: selected=alignment()
    else: selected=sensor_cases()
    scenarios=list(selected)
    a.destination.write_text(json.dumps(scenarios,indent=2)+"\n",encoding="utf-8")


if __name__=="__main__":main()
