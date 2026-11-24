"""Write the seeded, offline multi-pillar campaign for runMissionLab."""
import json
from pathlib import Path
import random
import sys


def cases():
    root=Path(__file__).resolve().parent
    base=json.loads((root/"camera-cases.json").read_bytes())[0]
    for n in range(20):
        seed=26112300+n
        rng=random.Random(seed)
        direction=("COUNTER","CLOCK")[n%2]
        near,far=("right","left") if direction=="COUNTER" else ("left","right")
        # Retain a northbound near-side witness for comparison with the original fixture.
        first={"id":near+"_60_50","color":rng.choice(["GREEN","RED"])}
        pillars=[first]
        for section in ["top",far]:
            gates=rng.choice([[0],[50],[100],[0,100]])
            for gate in gates:
                pillars.append(dict(id=f"{section}_{rng.choice([40,60])}_{gate}",color=rng.choice(["RED","GREEN"])))
        yield dict(base,id=f"course-{seed}",seed=seed,direction=direction,slot=first["id"],color=first["color"],
                   visibilityM=rng.choice([.58,.65,.72]),cameraLagS=rng.choice([.05,.10,.15]),
                   light=rng.choice([.68,.85,1.0]),pillars=pillars)


if __name__=="__main__":
    Path(sys.argv[1]).write_text(json.dumps(list(cases()),indent=2)+"\n")
