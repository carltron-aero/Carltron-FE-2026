"""Compare bearing-only and registered colour evidence on saved onboard image regions."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np

from replay_pillar_decision import load_recording


HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE/"camera"))
from registered_colour import lower_face_colour
from ring_observer import RingObserver
from virtual_field import VirtualField


def evaluate():
    metadata, frames, _ = load_recording()
    lens = json.loads((HERE/"camera/lens.json").read_bytes())
    field, reader = VirtualField(lens), RingObserver()
    pillar = metadata["pillar"]
    rows = []
    for index, (stamp, pose) in enumerate(zip(metadata["frames"], frames["anglesAndXY"], strict=True)):
        x, y, heading = pose
        dx, dy = pillar["x"] - x, pillar["y"] - y
        c, s = np.cos(heading), np.sin(heading)
        point = np.array((c*dx+s*dy, -s*dx+c*dy))
        xy = point - [field.forward, 0.]
        if not .13 <= np.linalg.norm(xy) <= .65 or abs(np.arctan2(xy[1], xy[0])) > .9:
            continue
        left, top = frames["origins"][index]
        background = np.zeros((1100,1100,3), np.uint8)
        background[top:top+150, left:left+150] = frames["patches"][index]
        pixel_x, pixel_y = frames["supportXY"][index].T
        background[pixel_y,pixel_x] = frames["supportRGB"][index]
        for intended in ("OTHER", "RED", "GREEN"):
            image = background
            if intended != "OTHER":
                image = field.frame(pose, [dict(pillar, color=intended)], background)
            ring, confidence = reader.classify(image, point-[.0975,0.])
            registered = lower_face_colour(image, lens, xy, -heading)
            rows.append(dict(frame=stamp["seq"], time_s=stamp["t"], intended=intended,
                             bearing_only=ring, bearing_confidence=round(confidence,3),
                             projected_face=registered,
                             accepted=ring if ring==registered else "OTHER"))
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    observations = evaluate()
    for intended in ("OTHER", "RED", "GREEN"):
        rows = [r for r in observations if r["intended"] == intended]
        print(intended, f"n={len(rows)}", *(f"{key}={sum(r[key]==intended for r in rows)}"
              for key in ("bearing_only", "projected_face", "accepted")))
    args.output.write_text(json.dumps(observations, indent=2) + "\n", encoding="utf-8")
