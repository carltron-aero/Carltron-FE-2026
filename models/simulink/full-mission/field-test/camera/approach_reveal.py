"""Release a sensor observation at a repeatable position on its first approach."""

import math


FORWARD = {"right":(0,1), "top":(-1,0), "left":(0,-1), "bottom":(1,0)}


class ApproachReveal:
    def __init__(self, lead_m, direction):
        if lead_m is not None and (not math.isfinite(lead_m) or not .05 <= lead_m <= 1.5):
            raise ValueError("A reveal line must be 0.05–1.5 m before the target.")
        if direction not in ("COUNTER","CLOCK"):
            raise ValueError("The reveal needs a designated track direction.")
        self.lead_m = lead_m
        self.direction = 1 if direction=="COUNTER" else -1
        self.event = None

    def observe(self, elapsed_s, car, target):
        if self.lead_m is None or self.event is not None:
            return True
        if target is None:
            return False
        fx,fy = (self.direction*k for k in FORWARD[target["section"]])
        dx,dy = target["x"]-car[0],target["y"]-car[1]
        lead = fx*dx+fy*dy
        lateral = abs(-fy*dx+fx*dy)
        approach_heading = fx*math.cos(car[2])+fy*math.sin(car[2])
        if 0. <= lead <= self.lead_m and lateral <= .58 and approach_heading >= math.cos(math.radians(45)):
            self.event = dict(time_s=elapsed_s, axle_lead_m=float(lead))
        return self.event is not None
