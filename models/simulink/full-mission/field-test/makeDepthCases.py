"""Matched full-mission range-reserve cases using identical camera and LiDAR settings."""
import json
from pathlib import Path
from makeSensorCases import comparisons

base = next(comparisons())
base.update(depthCamera=True, stopAtContact=True, cameraLagS=.18, firstSlotLidarRangeM=.26)
cases=[
    dict(base,id="depth-disabled",useDepthReserve=False),
    dict(base,id="depth-reserve",useDepthReserve=True),
    dict(base,id="depth-obscured",useDepthReserve=True,depthObscured=True),
]

if __name__=="__main__":
    Path(__file__).with_name("depth-cases.json").write_text(json.dumps(cases,indent=2)+"\n",encoding="utf-8")
