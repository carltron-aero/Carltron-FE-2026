"""A calibrated fisheye sign renderer and an image-only observer for the feedback bench."""
import base64
import json
from pathlib import Path

import cv2
import numpy as np

from optics import project
from sign_height_observation import estimate
from sign_silhouette import render_sign


class MissionCamera:
    def __init__(self, blank_until, observer="height"):
        root=Path(__file__).resolve().parent
        self.calibration=json.loads((root/"lens.json").read_bytes())
        self.background=cv2.imread(str(root/"radial-background.png"),cv2.IMREAD_COLOR)
        self.blank_until=blank_until
        self.events=[]
        self.examples={}
        self.ring=None
        if observer=="competition-ring":
            from ring_observer import RingObserver
            self.ring=RingObserver()
        elif observer!="height":
            raise ValueError("Unknown camera observer")

    def observe(self, time, pose, slot, surface):
        dx,dy=slot["x"]-pose.x,slot["y"]-pose.y
        c,s=np.cos(pose.yaw),np.sin(pose.yaw)
        camera_forward=.19822-.10072+self.calibration["parameters"][7]
        centre=np.array([c*dx+s*dy-camera_forward,-s*dx+c*dy])
        blank=time<self.blank_until
        rgb=self.background
        if not blank:
            rgb=render_sign(rgb,self.calibration,centre,.10,-pose.yaw,surface.lower())
        # The observer is given only pixels and a nominated geometric search
        # location. Colour is a property of the simulated surface above.
        if self.ring is not None:
            scanner_centre=centre+np.array([camera_forward-.0975,0.])
            label,confidence=self.ring.classify(rgb,scanner_centre)
            support=0
            result={"status":"competition_ring"}
        else:
            result=estimate(rgb,self.calibration,centre,-pose.yaw)
            label=result.get("colour","OTHER").upper()
            support=result.get("support_columns",0)
            confidence=support/9
        self.events.append([round(time,4),label,support,result["status"],round(float(np.linalg.norm(centre)),4)])
        group="blank" if blank else label
        if group not in self.examples and np.linalg.norm(centre)>.12:
            point=project(np.array([[*centre,.06-self.calibration["fixed_height_m"]]]),
                          self.calibration["parameters"],self.calibration["model"])[0]
            x,y=np.clip(np.rint(point).astype(int),64,1036)
            region=rgb[y-64:y+64,x-64:x+64]
            ok,data=cv2.imencode(".png",cv2.cvtColor(region,cv2.COLOR_RGB2BGR))
            assert ok
            self.examples[group]=dict(time=round(time,4),label=label,support=support,
                                      image=base64.b64encode(data).decode("ascii"))
        return label, confidence
