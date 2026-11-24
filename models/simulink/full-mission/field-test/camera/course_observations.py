"""Feed simulated range detections and RGB classifications to the archived planner."""
import math
import numpy as np
from sign_height_observation import estimate
from virtual_field import VirtualField


class CourseObservations:
    def __init__(self, config, lens):
        self.config=config
        self.field=VirtualField(lens)
        self.history={}
        self.events=[]
        self.pillars=[]
        self.confirmed=set()

    def sense(self, bridge, owner, args, pose, position, clock, index, slot_list, detect):
        if not self.pillars:
            slots={s["id"]:s for s in slot_list(args)}
            self.pillars=[dict(slots[p["id"]],color=p["color"]) for p in self.config["pillars"]]
        p=(position.x,position.y,position.yaw)
        self.confirmed={k for k,v in owner.shared.known_obstacle_colors.items() if v in ("RED","GREEN")}
        xy,ranges,visible=self.field.centres(p,self.pillars)
        selected=[i for i,q in enumerate(xy) if visible[i] and ranges[i]<=self.config["visibilityM"]
                  and abs(math.atan2(q[1],q[0]))<math.radians(66)]
        returns=[]
        for i in selected:
            item=self.pillars[i]
            side=np.array([-math.sin(p[2]),math.cos(p[2])])
            returns.extend([item["x"],item["y"]]+side*d for d in np.linspace(-.018,.018,36))
        hits=set()
        sensed_slots={}
        if returns:
            slots,hits,_,_=detect(np.array(returns),args,set(),pose)
            sensed_slots={s["id"]:s for s in slots}
        current,known,votes=owner.shared.update_obstacle_tracks(hits,args)
        # Render once for all colour queries in this simulated exposure.
        queries=[i for i in selected if self.pillars[i]["id"] in hits]
        if queries:
            rgb=self.field.frame(p,self.pillars,light=self.config["light"])
            for i in queries:
                sid=self.pillars[i]["id"]
                answer=estimate(rgb,self.field.lens,xy[i],-p[2])
                label=answer.get("colour","OTHER").upper()
                cols=answer.get("support_columns",0)
                self.events.append([round(clock-100,3),sid,label,cols])
                bucket=self.history.setdefault(sid,[])
                bucket.append(dict(real_measurement=True,measurement_id=f"{index}-{sid}",
                    label=label,request_t=clock-.035,result_t=clock-.005,age_ms=5.,confidence=cols/9))
        out=[]
        for slot in self.pillars:
            sid=slot["id"]
            if sid in current or sid in known:
                # Never convey the layout colour in the observation metadata.
                base={k:v for k,v in sensed_slots.get(sid,slot).items() if k!="color"}
                out.append(dict(base,current=sid in current,known=sid in known,recent_votes=votes.get(sid,0),
                    color_measurements=bridge.deliver_colour(self.history.get(sid,[]),clock),
                    known_color=owner.shared.known_obstacle_colors.get(sid,'')))
        return out
