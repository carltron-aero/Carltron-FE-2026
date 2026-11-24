"""Render a continuous native fisheye drive from a seeded Simulink trajectory."""
import argparse
import csv
import json
from pathlib import Path
import sys
import cv2
import numpy as np
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/"camera"))
from virtual_field import VirtualField


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("course",type=Path,help="Native course directory with report.json and trajectory.csv")
    p.add_argument("video",type=Path);p.add_argument("--fps",type=int,default=15)
    args=p.parse_args()
    if not 1<=args.fps<=100:p.error("fps must be between 1 and 100")
    report=json.loads((args.course/"report.json").read_bytes())
    pillars=report["coursePillars"]
    with (args.course/"trajectory.csv").open(newline="") as src:
        rows=np.array([[float(r[k]) for k in ("elapsedS","xM","yM","headingRad")]
                       for r in csv.DictReader(src)])
    rows[:,3]=np.unwrap(rows[:,3]); times=np.arange(0,rows[-1,0]+1e-7,1/args.fps)
    poses=np.column_stack([np.interp(times,rows[:,0],rows[:,k]) for k in (1,2,3)])
    field=VirtualField(json.loads((ROOT/"camera/lens.json").read_bytes()))
    video=cv2.VideoWriter(str(args.video),cv2.VideoWriter_fourcc(*"mp4v"),args.fps,(1100,1100))
    if not video.isOpened():raise OSError("Could not open video output: "+str(args.video))
    try:
        for pose in poses:
            rgb=field.frame(pose,pillars,light=report["config"]["light"])
            video.write(cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR))
    finally:
        video.release()
    print(len(times),"frames across",round(times[-1],2),"simulated seconds")


if __name__=="__main__":main()
