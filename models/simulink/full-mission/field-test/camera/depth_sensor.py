"""Geometry, arrival cadence and quantisation for the recorded SEN0581 module."""
from collections import deque
import json
import math
from pathlib import Path

import cv2
import numpy as np

from lidar_world import BAY_WALLS, ray_box, rotation

PROFILE = Path(__file__).with_name("depth_profile.json")


class DepthCamera:
    def __init__(self, config):
        self.profile = json.loads(PROFILE.read_bytes())
        self.config = config
        self.rng = np.random.default_rng(int(config.get("seed", 0))+98351)
        self.intervals = np.asarray(self.profile["sampleIntervalMs"])*.001
        self.size = self.profile["resolution"]
        self.delay = self.profile["simulatedArrivalDelayMs"]*.001
        self.forward = self.profile["mountForwardM"]
        self.height = self.profile["mountHeightM"]
        u = (np.arange(self.size)+.5)*2/self.size-1
        left, up = np.meshgrid(-u, -u)
        hfov,vfov = np.radians(self.profile["fieldOfViewDeg"])
        pitch = math.radians(config.get("depthPitchDeg", self.profile["mountPitchDeg"]))
        vertical = up*np.tan(vfov*.5)
        self.rays = np.column_stack(((math.cos(pitch)-math.sin(pitch)*vertical).ravel(),
            (left*np.tan(hfov*.5)).ravel(), (math.sin(pitch)+math.cos(pitch)*vertical).ravel()))
        self.rays /= np.linalg.norm(self.rays,axis=1,keepdims=True)
        self.next = 0.
        self.pending = deque()
        self.events = []
        self.images = []
        self.count = 0
        self.previous = self.fresh = None
        self.display_t = -1.

    def render(self, pose, pillars):
        x,y,yaw = pose
        transform = rotation(yaw)
        origin = np.r_[np.array([x,y])+transform@[self.forward,0.],self.height]
        rays = np.column_stack((self.rays[:,:2]@transform.T,self.rays[:,2]))
        dz = rays[:,2]
        ranges = np.where(dz<0, -self.height/np.minimum(dz,-1e-9), np.inf)
        boxes = [([-.5,-.5,0.],[.5,.5,.10])]
        boxes += [([*low,0.],[*high,.10]) for low,high in BAY_WALLS]
        boxes.extend([
            ([-1.52,-1.52,0.],[-1.5,1.52,.10]),([1.5,-1.52,0.],[1.52,1.52,.10]),
            ([-1.5,-1.52,0.],[1.5,-1.5,.10]),([-1.5,1.5,0.],[1.5,1.52,.10])])
        for pillar in pillars:
            x,y=pillar["x"],pillar["y"]
            boxes.append(([x-.025,y-.025,0.],[x+.025,y+.025,pillar.get("heightM",.10)]))
        for low,high in boxes:
            ranges = np.minimum(ranges,ray_box(origin,rays,np.asarray(low),np.asarray(high)))
        near,far = self.profile["rangeMeters"]
        valid = np.isfinite(ranges)&(ranges>=near)&(ranges<=far)
        distance = np.where(valid, np.maximum(0,ranges+self.rng.normal(0,.006,len(ranges))),0)
        raw = np.where(valid,np.rint(5.1*np.sqrt(distance*1000)),255).astype(np.uint8)
        loss = self.config.get("depthPixelLoss",.08)
        raw[self.rng.random(len(raw))<loss] = 255
        if self.config.get("depthObscured",False):
            raw[:]=255
        return raw.reshape(self.size,self.size)

    def approach(self, raw, pose):
        """Extract an elevated cluster in the forward corridor using only quantised pixels."""
        values=raw.ravel()
        metres=(values.astype(float)/5.1)**2*.001
        points=self.rays*metres[:,None]+[self.forward,0.,self.height]
        px,py,pz=points.T
        world=points[:,:2]@rotation(pose[2]).T+pose[:2]
        wx,wy=abs(world[:,0]),abs(world[:,1])
        near_map=(np.maximum(wx,wy)>=1.46)|((abs(wx-.5)<.05)&(wy<.55))|((abs(wy-.5)<.05)&(wx<.55))
        mask=((values>0)&(values<255)&(px>.26)&(px<.75)&(abs(py)<.18)&
              (pz>.030)&(pz<.18)&~near_map)
        count, components, stats, _=cv2.connectedComponentsWithStats(mask.reshape(raw.shape).astype(np.uint8),8)
        candidates=[]
        for label in range(1,count):
            _,_,width,height,area=stats[label]
            if area>=8 and width>=2 and height>=3:
                candidates.append(float(np.percentile(px[components.ravel()==label],25)))
        return min(candidates,default=None)

    def step(self, time, truth, estimate, pillars):
        if time+1e-9>=self.next:
            self.count+=1
            self.next=time+max(.01,float(self.rng.choice(self.intervals)))
            image=self.render(truth,pillars)
            distance=self.approach(image,estimate)
            self.pending.append((time+self.delay,time,distance,image))
        while self.pending and self.pending[0][0]<=time+1e-9:
            arrival,sampled,distance,image=self.pending.popleft()
            agrees=(distance is not None and self.previous is not None and
                    sampled-self.previous[0]<=.16 and abs(distance-self.previous[1])<=.075)
            self.previous=(sampled,distance) if distance is not None else None
            self.fresh=(sampled,distance) if agrees else None
            self.events.append([round(sampled,3),round(time,3),round(distance,4) if distance is not None else None,
                                bool(agrees),round(float(((image>0)&(image<255)).mean()),4)])
            if time-self.display_t>=.23:
                self.images.append([round(time,3),image[::4,::4].ravel().tolist()])
                self.display_t=time
        if self.fresh is None or time-self.fresh[0]>.13:
            return None
        return self.fresh[1]
