"""Run perception from raw simulated rays and rendered camera exposures."""
import math
import numpy as np

from course_observations import CourseObservations
from approach_reveal import ApproachReveal
from registered_colour import lower_face_colour
from lidar_world import RangeOdometry, rotation, contact
from ring_observer import RingObserver
from sign_height_observation import estimate


class SensorCourse(CourseObservations):
    def __init__(self, config, lens, outline=None):
        super().__init__(config,lens)
        self.range=RangeOdometry(config)
        variant = self.range.variant or {}
        self.camera_reveal = ApproachReveal(variant.get("cameraRevealLeadM"),config["direction"])
        self.colour_registration = []
        self.cluster_returns = {}
        self.reader=RingObserver() if config.get("observer")=="competition-ring" else None
        self.last_scan=0
        self.latest={}
        self.grid_margin=config.get("visibilityM",.8)
        self.last_confirmed={}
        self.commits=[]
        self.probes=[]
        self.outline=outline
        self.contact=None
        self.depth=None
        self.depth_range=None
        self.depth_reserved=0
        if config.get("depthCamera"):
            from depth_sensor import DepthCamera
            self.depth=DepthCamera(config)

    def motion(self, elapsed, position, args, slots):
        if not self.pillars:
            by_id={s["id"]:s for s in slots(args)}
            self.pillars=[dict(by_id[p["id"]],color=p["color"]) for p in self.config["pillars"]]
            if self.range.variant is not None:
                self.pillars=[self.range.pillar_profile.geometry(p) if p["id"]==self.config["slot"] else p
                              for p in self.pillars]
        car=np.array([position.x,position.y,position.yaw])
        if self.outline is not None and self.config.get("stopAtContact",False):
            solid=contact(car,self.outline,self.pillars)
            if solid:
                self.contact={"timeS":round(elapsed,3),"object":solid}
                raise RuntimeError("Simulated chassis contact with "+solid)
        estimate=self.range.step(elapsed,car,self.pillars)
        if self.depth:
            self.depth_range=self.depth.step(elapsed,car,estimate,self.pillars)
        return estimate

    def sense(self, bridge, owner, args, pose, position, clock, index, slot_list, detect):
        now=clock-100.
        actual=(position.x,position.y,position.yaw)
        feature = next((p for p in self.pillars if p["id"]==self.config["slot"]),None)
        camera_revealed = self.camera_reveal.observe(now,actual,feature)
        corrected=self.range.state
        estimated_rotation=rotation(-corrected[2])
        colours=owner.shared.known_obstacle_colors
        for key,value in colours.items():
            if self.last_confirmed.get(key)!=value:
                self.commits.append([round(now,3),key,value])
                self.last_confirmed[key]=value
        self.confirmed={k for k,v in colours.items() if v in ("RED","GREEN")}
        if self.range.sequence!=self.last_scan:
            self.last_scan=self.range.sequence
            points,stamp=self.range.scan
            slots,_,clusters,_=detect(points,args,set(),pose)
            self.latest={}
            self.cluster_returns={}
            for slot in slots:
                sid=slot["id"]
                if sid not in clusters or slot.get("centroid") is None: continue
                local=estimated_rotation@(np.asarray(slot["centroid"])-corrected[:2])-[.0975,0.]
                limit=self.grid_margin
                if sid==self.config["slot"] and sid not in self.confirmed:
                    limit=self.config.get("firstSlotLidarRangeM",limit)
                if np.linalg.norm(local)<=limit and abs(math.atan2(local[1],local[0]))<math.radians(66):
                    self.latest[sid]=slot
                    if self.config.get("sightlineSurfaceGuard"):
                        self.cluster_returns[sid]=np.asarray(clusters[sid])
            self.tracks=owner.shared.update_obstacle_tracks(set(self.latest),args)
        if not hasattr(self,"tracks"): return []
        current,known,votes=self.tracks
        lookups=[slot for slot in self.latest.values() if slot["id"] in current]
        if lookups:
            start,stop=self.config.get("blindWindow",[0,0])
            hidden=(start<=now<stop)
            rgb = self.field.mission_frame(actual,self.pillars,self.config,now,
                                           profile=self.range.pillar_profile,camera_revealed=camera_revealed)
            for slot in lookups:
                sid=slot["id"]
                local=estimated_rotation@(np.array([slot["x"],slot["y"]])-corrected[:2])
                if self.reader:
                    label,confidence=self.reader.classify(rgb,local-[.0975,0.])
                    support=0
                    registered_colour = self.config.get("sightlineRegistration",
                                                        self.config.get("sightlineCandidate", False))
                    if registered_colour and label in ("RED","GREEN"):
                        evidence = lower_face_colour(rgb, self.field.lens,
                                                    local-[self.field.forward,0.], -corrected[2])
                        self.colour_registration.append([round(now,3),sid,label,evidence])
                        if evidence != label:
                            label,confidence = "OTHER",0.
                else:
                    observation=estimate(rgb,self.field.lens,local-[self.field.forward,0.],-corrected[2])
                    label=observation.get("colour","OTHER").upper()
                    support=observation.get("support_columns",0)
                    confidence=support/9
                self.events.append([round(now,3),sid,label,support])
                self.probes.append([round(now,3),sid,label,round(confidence,3),hidden])
                bucket=self.history.setdefault(sid,[])
                bucket.append(dict(real_measurement=True,measurement_id=f"{index}-{sid}",
                    label=label,request_t=clock,result_t=clock,age_ms=0.,confidence=confidence))
        sensed=[]
        by_id={s["id"]:s for s in slot_list(args)}
        for sid in sorted(current|known):
            base=self.latest.get(sid,by_id[sid])
            sensed.append(dict(base,current=sid in current,known=sid in known,
                recent_votes=votes.get(sid,0),color_measurements=bridge.deliver_colour(self.history.get(sid,[]),clock),
                known_color=colours.get(sid,"")))
        return sensed

    def estimate(self, fallback, constructor):
        if self.range.scan is None:
            return constructor(valid=False)
        return constructor(valid=True,confidence=.9,x=fallback.x,y=fallback.y,h=fallback.h)
