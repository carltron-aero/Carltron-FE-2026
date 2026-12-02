"""Device-free first curve pilot: continuous path, OTOS frame and drive adapter.

Coordinates are field metres and counter-clockwise radians. DriveBase steering
has the opposite sign. The wheelbase / steering scale are existing navigation
defaults, not a measured new steering calibration.
"""
import math
from collections import deque
from types import SimpleNamespace


def wrap(h):
    return (h+math.pi)%(2*math.pi)-math.pi


def clamp(x,lo,hi):
    return max(lo,min(hi,x))


class RoundedCenterline:
    radius=.5
    corner_length=math.pi/4
    length=4+math.pi

    def __init__(self,direction='clockwise'):
        if direction not in ('clockwise','counterclockwise'):
            raise ValueError('Unknown direction')
        self.direction=direction

    def point(self,s):
        # Counterclockwise starts at (1,.5), with a full straight before its
        # first turn as well. A rotation is used, not a mirrored camera/frame.
        q=float(s)%self.length
        side=int(q//(1+self.corner_length))
        q-=side*(1+self.corner_length)
        if q<=1:
            x,y,h,k=2-q,.5,math.pi,0.
        else:
            a=-math.pi/2-(q-1)/self.radius
            x,y,h,k=1+self.radius*math.cos(a),1+self.radius*math.sin(a),a-math.pi/2,-2.
        for _ in range(side):x,y,h= y,3-x,h-math.pi/2
        if self.direction=='counterclockwise':x,h,k=3-x,math.pi-h,-k
        return SimpleNamespace(x=x,y=y,h=wrap(h),curvature=k)

    def project(self,x,y,lower=0.,upper=None):
        """Bounded local search, refined within one sample interval.

        This is intentionally not a global nearest-waypoint index. The caller
        carries unwrapped progress, including the last/first segment seam.
        """
        if upper is None:
            if not all(math.isfinite(v) for v in (x,y)):raise ValueError('Finite point required')
            # Independent map supervision needs the whole path. Analytic
            # primitive candidates avoid a 714-point Python scan at 100 Hz.
            tx=3-x if self.direction=='counterclockwise' else x;ty=y
            candidates=[]
            for side in range(4):
                offset=side*(1+self.corner_length)
                candidates.extend((offset+clamp(2-tx,0.,1.),offset+1,offset+1+self.corner_length))
                a=math.atan2(ty-1,tx-1)
                if -math.pi<=a<=-math.pi/2:
                    candidates.append(offset+1+(-math.pi/2-a)*self.radius)
                tx,ty=3-ty,tx
            best=min(candidates,key=lambda s:(x-self.point(s).x)**2+(y-self.point(s).y)**2)
            p=self.point(best)
            return best,math.hypot(x-p.x,y-p.y),p
        upper=float(upper)
        if not all(math.isfinite(v) for v in (x,y,lower,upper)) or upper<lower:
            raise ValueError('Finite projection interval required')
        n=max(1,math.ceil((upper-lower)/.01))
        def distance(s):
            p=self.point(s);return (x-p.x)**2+(y-p.y)**2
        best=min((lower+(upper-lower)*i/n for i in range(n+1)),key=distance)
        lo=max(lower,best-.011);hi=min(upper,best+.011)
        for _ in range(12):
            a=lo+(hi-lo)/3;b=hi-(hi-lo)/3
            if distance(a)<distance(b):hi=b
            else:lo=a
        s=(lo+hi)/2;p=self.point(s)
        return s,math.hypot(x-p.x,y-p.y),p


class Progress:
    def __init__(self,path,initial_s=0.):
        if not math.isfinite(initial_s) or not 0<=initial_s<path.length:raise ValueError('Initial progress outside first lap')
        self.path=path;self.s=initial_s;self.previous_t=None

    def update(self,pose,now):
        if self.previous_t is not None and not 0<=now-self.previous_t<=.12:
            raise ValueError('Path control deadline missed')
        dt=.02 if self.previous_t is None else now-self.previous_t
        # No jump to another side, and no jump a whole lap at the start seam.
        upper=self.s+max(.06,1.2*dt+.025)
        s,d,p=self.path.project(pose.x,pose.y,max(0.,self.s-.04),upper)
        if d>.22:raise ValueError('Local path tracking error exceeds 22 cm')
        self.s=max(self.s,s);self.previous_t=now
        return dict(progress_m=self.s,cross_track_m=d,
                    heading_error_rad=wrap(pose.h-p.h),nominal_curvature=p.curvature)


class PurePursuit:
    def __init__(self,path,*,wheelbase=.104,steering_scale_deg=40.,initial_s=0.,smooth_straights=False,prediction_s=0.):
        self.path=path;self.progress=Progress(path,initial_s);self.last=0.;self.previous=None
        self.wheelbase=wheelbase;self.scale=math.radians(steering_scale_deg)
        self.smooth_straights=smooth_straights
        if not 0<=prediction_s<=.12:raise ValueError('Bounded steering prediction required')
        self.prediction_s=prediction_s

    def step(self,pose,speed,now):
        if not all(math.isfinite(v) for v in (pose.x,pose.y,pose.h,speed,now)):
            raise ValueError('Finite navigation state required')
        row=self.progress.update(pose,now)
        control=pose;control_progress=row['progress_m']
        lead=self.prediction_s*clamp((abs(speed)-.6)/.5,0.,1.)
        if lead>0:
            x,y,h=arc_pose(pose.x,pose.y,pose.h,abs(speed)*lead,pose.vh/max(abs(speed),.05))
            control=SimpleNamespace(x=x,y=y,h=h)
            control_progress,_,_=self.path.project(x,y,row['progress_m'],row['progress_m']+abs(speed)*lead*1.3+.03)
        lookahead=clamp(.22+.12*abs(speed),.22,.36)
        if self.prediction_s:lookahead=clamp(.25+.12*abs(speed),.25,.46)
        blend=0.
        if self.smooth_straights and abs(self.path.point(control_progress).curvature)<.1:
            room=next((d for d in (.05,.10,.15,.20,.25,.30,.35,.40,.45,.50,.55,.60)
                if abs(self.path.point(control_progress+d).curvature)>.1),.65)
            if self.prediction_s and room<.65:
                lo=max(0.,room-.05);hi=room
                for _ in range(12):
                    mid=(lo+hi)/2
                    if abs(self.path.point(control_progress+mid).curvature)>.1:hi=mid
                    else:lo=mid
                room=lo
            blend=clamp((room-lookahead)/.15,0.,1.)
            if self.prediction_s:blend=blend*blend*(3-2*blend)
            lookahead+=.10*blend
        target=self.path.point(control_progress+lookahead)
        dx,dy=target.x-control.x,target.y-control.y
        lateral=-dx*math.sin(control.h)+dy*math.cos(control.h)
        curvature=2*lateral/max(dx*dx+dy*dy,.01)
        requested=clamp(-math.atan(self.wheelbase*curvature)/self.scale,-.76,.76)
        dt=.02 if self.previous is None else now-self.previous
        unfiltered=requested
        tau=.05*blend*(1-lead/self.prediction_s if self.prediction_s else 1.)
        if self.smooth_straights and tau>1e-9:
            requested=self.last+(1-math.exp(-dt/tau))*(requested-self.last)
        applied=clamp(requested,self.last-2.5*dt,self.last+2.5*dt)
        self.last=applied;self.previous=now
        return dict(row,lookahead_m=lookahead,target_xy=[target.x,target.y],straight_smoothing_blend=blend,
            steering_prediction_s=lead,control_progress_m=control_progress,
            control_pose=dict(x=control.x,y=control.y,h=control.h),
            steering_unfiltered=unfiltered,
            curvature_requested=curvature,steering_requested=requested,steering=applied,
            applied_curvature=-math.tan(applied*self.scale)/self.wheelbase)


class OtosFrame:
    """One initial frame transform; firmware has already applied mount offset."""
    def __init__(self,seed,field_pose):
        self.seed=(seed.x,seed.y);self.field=tuple(field_pose)
        self.angle=wrap(field_pose[2]-math.radians(seed.h))

    def pose(self,sample,now):
        age=now-sample.t
        if not -.01<=age<=.12:raise ValueError('Fresh OTOS pose required')
        prediction=clamp(age,0.,.04)
        dx=sample.x-self.seed[0]+sample.vx*prediction
        dy=sample.y-self.seed[1]+sample.vy*prediction
        c,s=math.cos(self.angle),math.sin(self.angle)
        return SimpleNamespace(x=self.field[0]+c*dx-s*dy,y=self.field[1]+s*dx+c*dy,
            h=wrap(math.radians(sample.h+sample.vh*prediction)+self.angle),
            vx=c*sample.vx-s*sample.vy,vy=s*sample.vx+c*sample.vy,
            vh=math.radians(sample.vh),t=sample.t,prediction_s=prediction)


class SpeedDriveAdapter:
    """Exactly one velocity loop; only the guard may forward actual outputs."""
    def __init__(self,controller,guard):self.controller=controller;self.guard=guard

    def step(self,sample,now,steering,curvature,*,stopping=False,inhibit_acceleration=False,full_duty=False):
        if stopping and self.controller.target!=0:self.controller.set_target(0.)
        old_duty=self.controller.duty if inhibit_acceleration or full_duty else 0.
        old_integral=self.controller.integral if inhibit_acceleration or full_duty else 0.
        dt=now-self.controller.previous if full_duty else 0.
        row=self.controller.step(sample,now)
        row['translation_quality_acceleration_inhibited']=bool(inhibit_acceleration and not stopping)
        if inhibit_acceleration and not stopping:
            row['applied_duty']=min(old_duty,row['applied_duty'])
            self.controller.duty=row['applied_duty'];self.controller.integral=old_integral
            row['integral_duty']=old_integral
        if full_duty and not stopping:
            duty=min(self.controller.p['maximum_duty'],old_duty+self.controller.p['duty_slew_per_s']*dt)
            if inhibit_acceleration:duty=min(duty,old_duty)
            self.controller.duty=duty;self.controller.integral=old_integral
            row.update(full_duty_stage=True,requested_duty=self.controller.p['maximum_duty'],
                       applied_duty=duty,integral_duty=old_integral)
        self.guard.command(row['applied_duty'],steering,curvature)
        return row


class OtosMotionCheck:
    """Detect gross fresh-but-frozen PVA without treating status bits as proof.

    Six centimetres of position/velocity disagreement over about 0.2 seconds is
    a pilot fault threshold, not a calibrated optical quality estimate. Healthy
    stationary data is intentionally expected in a physically inert rehearsal.
    """
    def __init__(self,*,require_motion=True,check_consistency=True):
        self.rows=deque(maxlen=60);self.require_motion=require_motion
        self.started=None;self.seen_moving=False;self.still_since=None
        self.check_consistency=check_consistency

    def update(self,sample,reference):
        if self.rows and sample.t<=self.rows[-1].t:return None
        if self.started is None:self.started=sample.t
        self.rows.append(sample)
        while len(self.rows)>2 and sample.t-self.rows[1].t>=.20:self.rows.popleft()
        if self.check_consistency and len(self.rows)>1 and sample.t-self.rows[0].t>=.15:
            ix=iy=0.
            for a,b in zip(self.rows,list(self.rows)[1:]):
                dt=b.t-a.t;ix+=(a.vx+b.vx)*dt/2;iy+=(a.vy+b.vy)*dt/2
            first=self.rows[0]
            if math.hypot(sample.x-first.x-ix,sample.y-first.y-iy)>.06:
                return 'otos_position_velocity_inconsistent'
        speed=math.hypot(sample.vx,sample.vy)
        if speed>.12:self.seen_moving=True
        if self.require_motion and reference>.3 and speed<.03:
            if self.still_since is None:self.still_since=sample.t
            if self.seen_moving and sample.t-self.still_since>.20:return 'otos_motion_missing'
            if not self.seen_moving and sample.t-self.started>1.1:return 'otos_launch_motion_missing'
        else:self.still_since=None
        return None


def map_clearance(x,y):
    outer=min(x,y,3-x,3-y)
    dx=max(1-x,0.,x-2);dy=max(1-y,0.,y-2)
    inner=math.hypot(dx,dy) if dx or dy else -min(x-1,2-x,y-1,2-y)
    return min(outer,inner)


def arc_pose(x,y,h,distance,curvature):
    if abs(curvature)<1e-8:return x+distance*math.cos(h),y+distance*math.sin(h),h
    a=h+distance*curvature
    return x+(math.sin(a)-math.sin(h))/curvature,y-(math.cos(a)-math.cos(h))/curvature,wrap(a)
