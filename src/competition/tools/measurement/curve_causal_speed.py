"""Causal bounded speed channel, separate from the raw pose-filter posterior."""
import math


class CausalSpeedChannel:
    def __init__(self,maximum_acceleration=6.):
        if not math.isfinite(maximum_acceleration) or not 3.<=maximum_acceleration<=6.:
            raise ValueError('Bounded characterization acceleration required')
        self.limit=maximum_acceleration;self.previous=None;self.t=None

    def update(self,row):
        t=row[0];vx,vy=row[4:6];raw=math.hypot(vx,vy)
        if not all(math.isfinite(v) for v in (t,vx,vy,row[6])):raise ValueError('Non-finite speed state')
        if self.t is not None and t<self.t-1e-9:raise ValueError('Speed publication clock regressed')
        dt=0. if self.t is None else max(0.,t-self.t)
        prior=raw if self.previous is None else math.hypot(*self.previous)
        bound=self.limit*dt
        speed=raw if self.t is None else max(max(0.,prior-bound),min(prior+bound,raw))
        if raw>1e-9:direction=vx/raw,vy/raw
        elif prior>1e-9:
            angle=math.atan2(self.previous[1],self.previous[0])+row[6]*dt
            direction=math.cos(angle),math.sin(angle)
        else:direction=1.,0.
        result=list(row);result[4:6]=[speed*v for v in direction]
        self.previous=tuple(result[4:6]);self.t=t
        return result,dict(t=t,raw_speed_mps=raw,control_speed_mps=speed,
            limited=abs(raw-speed)>1e-9,maximum_acceleration_mps2=self.limit)
