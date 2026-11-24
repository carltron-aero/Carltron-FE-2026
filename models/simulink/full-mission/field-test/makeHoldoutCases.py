"""Freeze a separate campaign of full courses before running the sensor model."""
import json
from pathlib import Path
import random

from makeSensorCases import comparisons

def make_cases():
    nominal=next(comparisons())
    for index,seed in enumerate(range(11736020,11736032)):
        rng=random.Random(seed)
        direction="COUNTER" if index%2==0 else "CLOCK"
        first="right" if direction=="COUNTER" else "left"
        opposite="left" if first=="right" else "right"
        primary=f"{first}_60_50"
        primary_colour=rng.choice(("RED","GREEN"))
        pillars=[dict(id=primary,color=primary_colour)]
        for side in ("top",opposite):
            positions=rng.choice(((0,), (50,), (100,), (0,100)))
            for position in positions:
                pillars.append(dict(id=f"{side}_{rng.choice((40,60))}_{position}",
                                    color=rng.choice(("RED","GREEN"))))
        yield dict(nominal,id=f"holdout-{seed}",seed=seed,direction=direction,
                   slot=primary,color=primary_colour,pillars=pillars,
                   lidarLatencyS=rng.choice((.04,.05,.07)),cameraLagS=rng.choice((.05,.10,.15)),
                   visibilityM=rng.choice((.56,.68,.78)),light=rng.choice((.68,.85,1.0)),
                   odometryScale=rng.choice((.99,1.01,1.02)),gyroBiasDegS=rng.choice((-.8,-.5,.5,.8)),
                   stopAtContact=True)

if __name__=="__main__":
    target=Path(__file__).with_name("sensor-holdout.json")
    target.write_text(json.dumps(list(make_cases()),indent=2)+"\n",encoding="utf-8")
