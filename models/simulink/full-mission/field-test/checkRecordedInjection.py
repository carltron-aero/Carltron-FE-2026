"""Reconstruct the original, red and green searches using the supplied native camera crops."""
from pathlib import Path
import json
import sys
import numpy as np

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/"camera"))
from virtual_field import VirtualField,insert_scan,pose_for_frame
from sign_height_observation import estimate
from ring_observer import load_reader


def main():
    lens=json.loads((ROOT/"camera/lens.json").read_bytes())
    field=VirtualField(lens)
    fixture=np.load(ROOT/"results/recorded-patches.npz",allow_pickle=False)
    data=json.loads((ROOT/"replay-media/injection.js").read_text().split("=",1)[1].strip().rstrip(";"))
    for row,patch,(x,y),pose,sequence,sample,colours in zip(data["frames"],fixture["patches"],fixture["origins"],
            fixture["anglesAndXY"],fixture["sourceFrame"],fixture["supportXY"],fixture["supportRGB"],strict=True):
        assert row["seq"]==sequence
        raw=np.zeros((1100,1100,3),dtype=np.uint8);raw[y:y+150,x:x+150]=patch
        raw[sample[:,1],sample[:,0]]=colours
        pillar=data["pillar"];xy=field.centres(pose,[pillar])[0][0]
        enc=[]
        for colour in (None,"RED","GREEN"):
            image=raw if colour is None else field.frame(pose,[dict(pillar,color=colour)],raw)
            enc.append(estimate(image,lens,xy,-pose[2]).get("colour","OTHER").upper())
        assert enc==row["labels"],(sequence,enc,row["labels"])
    reader=load_reader();gold=[s for row in data["frames"] for s in row["ringLabels"]]
    for vectors,target in zip(np.split(fixture["ringVectors"],fixture["ringEnds"][:-1]),gold,strict=True):
        y,u,v=vectors.T;b,g,r=reader._yuv_to_bgr_vec(y,u,v)
        label,confidence,_=reader._classify_bgr_vectors(y,b,g,r)
        assert (label.upper() if confidence>=.45 and label.upper() in ("RED","GREEN") else "OTHER")==target
    assert pose_for_frame(2.,[0.,1.],np.zeros((2,3))) is None
    assert pose_for_frame(.5,[0.,1.],np.zeros((2,3))) is None
    out,changed=insert_scan([.8,0],[0,0],[.02,1.],[dict(x=1.1,y=0)])
    assert np.allclose(out,[.02,.275]) and list(changed)==[False,True]
    print("Both observers reproduced all 75 results. Gap, extrapolation and nearer-return checks passed.")


if __name__=="__main__":main()
