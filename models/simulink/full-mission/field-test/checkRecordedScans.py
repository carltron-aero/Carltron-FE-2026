"""Run the frozen competition slot detector on both versions of each recorded scan."""
import json,math
from pathlib import Path
import sys
from unittest.mock import patch
import numpy as np
ROOT=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT/"camera"),str(ROOT.parent/"runtime/src/prod")]
from virtual_field import insert_scan
from robot_core.perception import Pose,detect_obstacle_slots,parse_args

def main():
    with patch("sys.platform","linux"):
        settings=parse_args(["--direct-competition-control","--no-drive-control"],memory_only_replay=True)
    saved=np.load(ROOT/"results/recorded-scans.npz",allow_pickle=False)
    info=json.loads((ROOT/"replay-media/injection.js").read_text().split("=",1)[1].strip().rstrip(";"))
    results=[]
    for scan,raw,p,angles in zip(info["scanComparisons"],saved["raw"],saved["pose"],saved["angles"],strict=True):
        origin=p[:2]+.0975*np.array([math.cos(p[2]),math.sin(p[2])])
        a=angles[0]+p[2]+np.arange(len(raw))*angles[1]
        changed,mask=insert_scan(origin,a,raw,[info["pillar"]])
        assert int(mask.sum())==scan["inserted"]
        pair=[]
        for stream in (raw,changed):
            valid=np.isfinite(stream)&(stream>=settings.lidar_min_range_m)
            pts=origin+np.stack((np.cos(a[valid]),np.sin(a[valid])),axis=1)*stream[valid,None]
            pose=Pose(t=scan["t"],x=p[0],y=p[1],h=math.degrees(p[2]))
            rows,hits,_,_=detect_obstacle_slots(pts,settings,set(),pose)
            slot=next(r for r in rows if r["id"]=="right_40_100")
            pair.append(dict(detected=slot["id"] in hits,points=slot["point_count"]))
        results.append(dict(timeS=scan["t"],original=pair[0],withPillar=pair[1]))
    print(json.dumps(results,indent=2))

if __name__=="__main__": main()
