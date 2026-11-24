"""One camera geometry for a simulated field and augmentation of native RGB frames.

Positions use the centre of the mat as origin and the rear axle as body origin.
Inputs are local arrays. This module has no robot I/O.
"""
import math
import cv2
import numpy as np
from optics import unproject, wall_ranges
from sign_silhouette import render_sign


class VirtualField:
    def __init__(self, calibration):
        self.lens = calibration
        self.forward = .19822 - .10072 + calibration["parameters"][7]
        # The large neutral surfaces have little spatial detail. Render these
        # at lower resolution and render pillars at native resolution.
        axis = (np.arange(160) + .5) * 1100 / 160 - .5
        xx, yy = np.meshgrid(axis, axis)
        self.rays, self.domain = unproject(np.stack((xx, yy), axis=-1),
            calibration["parameters"], calibration["model"])

    def centres(self, pose, pillars):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        origin = np.array([x + c*self.forward, y + s*self.forward])
        if not pillars:
            return np.empty((0,2)),np.empty(0),np.zeros(0,dtype=bool)
        relative = np.array([[p["x"], p["y"]] for p in pillars]) - origin
        ranges = np.linalg.norm(relative, axis=1)
        wall = wall_ranges(origin+1.5, relative/np.maximum(ranges[:,None], 1e-9))
        xy = relative @ np.array([[c, -s], [s, c]])
        return xy, ranges, ranges + .036 < wall

    def backdrop(self, pose):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        origin = np.array([x+c*self.forward, y+s*self.forward])+1.5
        ray = self.rays
        direction = ray[..., :2] @ np.array([[c,s],[-s,c]])
        distance, face = wall_ranges(origin, direction, return_faces=True)
        height = self.lens["fixed_height_m"]
        window_z = height + distance * ray[..., 2]
        floor = np.where(ray[..., 2] < -1e-6, -height/np.minimum(-1e-6,ray[..., 2]), 1e4)
        hits_floor = floor < distance
        walls = (window_z >= 0) & (window_z <= .10) & ~hits_floor
        shade = np.full(self.domain.shape, 46, dtype=np.uint8)
        shade[hits_floor] = 191
        shade[walls] = np.where(face[walls] >= 4, 82, 98)
        shade[~self.domain] = 12
        return cv2.cvtColor(cv2.resize(shade,(1100,1100)),cv2.COLOR_GRAY2RGB)

    def frame(self, pose, pillars, background=None, light=1.0):
        """Composite the visible pillars, far to near. The input frame is preserved."""
        image = self.backdrop(pose) if background is None else background
        if image.shape != (1100,1100,3) or image.dtype != np.uint8:
            raise ValueError("Expected calibrated native RGB, 1100 × 1100 pixels.")
        xy, ranges, visible = self.centres(pose, pillars)
        for i in np.argsort(ranges)[::-1]:
            if visible[i] and .06 < ranges[i] < 3.1:
                p = pillars[i]
                image = render_sign(image,self.lens,xy[i],p.get("height_m",.10),-pose[2],p["color"].lower(),
                                    light,profile=p.get("profile"),width=p.get("width_m",.05),depth=p.get("depth_m",.05))
        return image

    def mission_frame(self, pose, pillars, config, elapsed, *, profile=None, camera_revealed=True):
        """Render the same scheduled scene for the onboard reader and replay."""
        start,stop = config.get("blindWindow",(0.,0.))
        visible = [] if start<=elapsed<stop else pillars
        variant = config.get("pillarMatrix")
        if variant is not None:
            scene = [p for p in visible if p["id"]!=config["slot"]]
            target = next((p for p in visible if p["id"]==config["slot"]),None)
            if target is not None:
                if camera_revealed and elapsed>=variant["cameraOnsetS"]:
                    scene.append(dict(target,profile=profile,color=variant.get("cameraColour",target["color"])))
                elif variant.get("targetKind")=="existing":
                    scene.append(dict(target,color="NEUTRAL"))
            visible = scene
        rgb = self.frame(pose,visible,light=config["light"])
        return profile.expose(rgb) if profile is not None else rgb


def pose_for_frame(frame_time, times, poses, max_gap=.12):
    """Bracket exposure in synchronized Optical Motion Tracking time. No extrapolation."""
    times=np.asarray(times); poses=np.asarray(poses)
    j=np.searchsorted(times,frame_time)
    if j<len(times) and frame_time==times[j] and np.isfinite(poses[j]).all():
        return poses[j].copy()
    if j==0 or j==len(times) or times[j]-times[j-1]>max_gap:
        return None
    a,b=poses[j-1],poses[j]
    if not np.isfinite([a,b]).all() or times[j]<=times[j-1]:
        return None
    u=(frame_time-times[j-1])/(times[j]-times[j-1])
    delta=b-a
    delta[2]=math.atan2(math.sin(delta[2]),math.cos(delta[2]))
    return a+u*delta


def insert_scan(beam_origins, world_angles, real_ranges, pillars, *, profile=None, capture=0):
    """Create a separate range stream. Keep nearer physical returns on each ray.

    All distances are metres. Beam origins may be shared or individually
    time-registered. An absent physical return is represented by NaN.
    """
    raw=np.asarray(real_ranges,dtype=float)
    angles=np.asarray(world_angles,dtype=float)
    if raw.ndim!=1 or angles.shape!=raw.shape: raise ValueError("Expected one angle per range")
    origins=np.broadcast_to(beam_origins,(len(raw),2))
    rays=np.column_stack((np.cos(angles),np.sin(angles)))
    nearest=wall_ranges(origins+1.5,rays)
    virtual=np.full(len(raw),np.inf)
    for pillar in pillars:
        delta=np.array([pillar["x"],pillar["y"]])-origins
        # Rays parallel to a slab hit it only if their origin is inside it.
        parallel=np.abs(rays)<1e-12
        inv=1/np.where(parallel,1.,rays)
        half=np.array([pillar.get("width_m",.05),pillar.get("depth_m",.05)])/2
        a,b=(delta-half)*inv,(delta+half)*inv
        enter=np.max(np.where(parallel,-np.inf,np.minimum(a,b)),axis=1)
        leave=np.min(np.where(parallel,np.inf,np.maximum(a,b)),axis=1)
        valid=(enter>0)&(leave>=enter)&(enter<nearest)&~np.any(parallel&(np.abs(delta)>half),axis=1)
        virtual=np.where(valid,np.minimum(virtual,enter),virtual)
    if profile is not None:
        return profile.returns(raw, virtual, np.isfinite(virtual), capture)
    change=np.isfinite(virtual)&(~np.isfinite(raw)|(virtual<raw))
    return np.where(change,virtual,raw),change
