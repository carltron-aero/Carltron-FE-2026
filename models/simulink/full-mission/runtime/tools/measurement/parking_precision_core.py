"""Hardware-free reverse precision: schedule, signed paths and motion states.

All distances refer to the rear axle. A target is frozen at trial creation;
neither optical endpoint measurements nor return manoeuvres can alter it.
"""
from collections import deque
from dataclasses import dataclass, asdict
import math


def wrap(h):return (h+math.pi)%(2*math.pi)-math.pi
def clamp(x,lo,hi):return max(lo,min(hi,x))


FORWARD_APPROACH_LIMIT_MPS=.95


class SignedMotion:
    """Recent signed rear-axle displacement from raw OTOS samples."""
    def __init__(self, direction):
        self.direction=direction
        self.rows=deque()
        self.travel=0.

    def update(self, pose, now, *, healthy=True):
        if (not healthy or pose is None or not pose.finite() or not -.01<=now-pose.t<=.05):
            self.rows.clear()
            return None,False
        if self.rows:
            previous,_=self.rows[-1]
            dt=pose.t-previous.t
            if not 0<=dt<=.055:
                self.rows.clear()
            elif dt:
                h=previous.h+wrap(pose.h-previous.h)/2
                self.travel+=self.direction*((pose.x-previous.x)*math.cos(h)+(pose.y-previous.y)*math.sin(h))
        if not self.rows or pose.t>self.rows[-1][0].t:
            self.rows.append((pose,self.travel))
        while len(self.rows)>1 and pose.t-self.rows[1][0].t>=.075:
            self.rows.popleft()
        age=pose.t-self.rows[0][0].t
        if age<.060 or len(self.rows)<4:
            return None,False
        displacement=self.travel-self.rows[0][1]
        return displacement/age, displacement<=-.005


MIDPOINT_BLEND_S = .055
MIDPOINT_IMMEDIATE_M = .002
MIDPOINT_CONFIRMED_M = .005


class PrecisionVelocity:
    """Motion-qualified launch, fast release and bounded hold PI.

    Feedforward constants are starting hypotheses, not reverse calibration.
    Large downward changes after breakaway are permitted; upward effort stays
    slew-limited. This is separate from the older PWM experiment controller.
    """
    def __init__(self,mode,target,maximum=.60,*,loaded=False,acquisition_ceiling=None,soft_launch=False,
                 forward_approach=False,rolling_floor=0.,bumpless_launch=False,acquisition_slew=None):
        self.target_limit=FORWARD_APPROACH_LIMIT_MPS if forward_approach and mode=='brake' and not loaded else .25
        if mode not in ('coast','brake') or not 0<target<=self.target_limit:raise ValueError('Low-speed mode/target')
        if not 0<=rolling_floor<=maximum:raise ValueError('Rolling duty floor outside the output range')
        self.mode,self.target,self.maximum=mode,target,maximum
        self.loaded=loaded
        self.acquisition_ceiling=acquisition_ceiling
        self.acquisition_slew=acquisition_slew
        self.soft_launch=soft_launch
        self.bumpless_launch=bumpless_launch
        self.forward_approach=forward_approach
        self.rolling_floor=rolling_floor
        self.phase='acquire';self.last_output=0.;self.integral=0.;self.filtered=0.;self.still=0.;self.attempts=1

    def feedforward(self,target):
        return (.44+.20*target) if self.mode=='coast' else (.05+target/2.4)

    def retarget(self,target):
        if not 0<target<=self.target_limit:raise ValueError('Velocity target outside the configured range')
        if self.phase=='regulate':
            self.integral=clamp(self.integral+self.feedforward(target)-self.feedforward(self.target),0.,self.maximum)
        self.target=target

    def update(self,velocity,dt,displacement,*,motion_speed=None):
        if not all(math.isfinite(v) for v in (velocity,dt,displacement)) or not 0<dt<=.10:
            raise ValueError('Finite fresh velocity-loop input required')
        self.filtered+=(1-math.exp(-dt/.035))*(velocity-self.filtered)
        ff=self.feedforward(self.target)
        motion=motion_speed if (self.loaded or self.bumpless_launch) and motion_speed is not None else velocity
        error=self.target-self.filtered
        kp,ki=((.17,.25) if self.forward_approach else (.40,.45) if self.loaded
               else (.06,.18) if self.mode=='coast' else (.10,.25))
        if self.phase=='acquire' and motion>(.012 if self.loaded else .01) and displacement>.0005:
            self.phase='regulate';self.still=0.
            self.integral=(clamp(self.last_output-kp*error,0.,self.maximum)
                           if self.loaded or self.bumpless_launch else ff)
            if self.soft_launch:
                # Breakaway duty can be much higher than rolling duty.
                self.integral=min(self.integral,ff)
        if self.phase=='acquire':
            threshold=.47 if self.mode=='coast' else .06
            slew=self.acquisition_slew
            if slew is None:slew=.30 if self.last_output<threshold else .10 if self.loaded else .06
            request=self.last_output+slew*dt
        else:
            raw=self.integral+kp*error
            if (self.rolling_floor<raw<self.maximum or raw<=self.rolling_floor and error>0
                    or raw>=self.maximum and error<0):
                self.integral=clamp(self.integral+ki*error*dt,0.,self.maximum)
            if self.forward_approach:
                self.integral=clamp(self.integral,max(0.,ff-.02),min(self.maximum,ff+.02))
            request=self.integral+kp*error
            self.still=self.still+dt if abs(motion)<.006 else 0.
            if self.still>.40:
                self.phase='acquire';self.attempts+=1;self.still=0.
        request=clamp(request,self.last_output-1.5*dt,self.last_output+.30*dt)
        maximum=self.acquisition_ceiling if self.phase=='acquire' and self.acquisition_ceiling is not None else self.maximum
        floor=min(self.rolling_floor,self.last_output+.30*dt) if self.phase=='regulate' else 0.
        self.last_output=clamp(request,floor,maximum)
        return self.last_output


class ParkingDutyController:
    """Measured Drive/Brake rolling effort with a separate breakaway effort.

    Values are prospective settings from the v60 short-leg duty and speed
    traces. The straight curve has little data below 0.14 m/s. Its low end
    also uses the earlier rolling-hold measurements as a prior.
    """
    ARC_EFFORT={
        'reverse_entry_turn':(.150,.131),
        'parking_turn':(.120,.130),
        'unpark_turn':(.158,.140),
        'unpark_lane_turn':(.130,.125),
        'turnaround_forward':(.158,.140),
        'turnaround_reverse':(.120,.130),
    }
    STRAIGHT_POINTS=((.10,.093),(.12,.098),(.15,.105),(.20,.111),(.30,.126),(.40,.141))  # Upper points are pilot extrapolations.
    STAGING_POINTS=((.10,.093),(.12,.098),(.15,.105),(.20,.120),(.27,.156),
                    (.31,.180),(.40,.235),(.50,.295))

    def __init__(self,target,leg,*,launch_hold_ceiling=None,staging_ceiling=None):
        self.loaded=leg in self.ARC_EFFORT
        if staging_ceiling is not None and (leg!='reverse_to_staging' or staging_ceiling not in (.30,.40,.50)):
            raise ValueError('Calibrated staging speed is available on the straight reverse only')
        self.staging_ceiling=staging_ceiling
        self.maximum_straight_speed=.40 if leg=='reverse_to_staging' else .30
        if staging_ceiling is not None:self.maximum_straight_speed=staging_ceiling
        self.launch_duty,self.arc_rolling_duty=self.ARC_EFFORT.get(leg,(.120,None))
        self.acquisition_ceiling=launch_hold_ceiling if launch_hold_ceiling is not None else .22 if self.loaded else .18
        self.rolling_ceiling=self.acquisition_ceiling if staging_ceiling is None else {.30:.21,.40:.27,.50:.32}[staging_ceiling]
        self.launch_slew=.10 if self.loaded else .18
        self.phase='acquire';self.attempts=1
        self.last_output=self.launch_duty
        self.trim=0.;self.filtered=0.;self.still=0.
        self.acquisition_elapsed=0.;self.launch_position=None;self.rolling_elapsed=0.
        self.retarget(target)

    def retarget(self,target):
        limit=.20 if self.loaded else self.maximum_straight_speed
        if not math.isfinite(target) or not 0<target<=limit:
            raise ValueError('Parking velocity target outside the bounded test range')
        self.target=target

    def feedforward(self):
        if self.loaded:return self.arc_rolling_duty+.30*(self.target-.15)
        points=self.STAGING_POINTS if self.staging_ceiling is not None else self.STRAIGHT_POINTS
        for (s0,u0),(s1,u1) in zip(points,points[1:]):
            if self.target<=s1:
                return u0+(u1-u0)*clamp((self.target-s0)/(s1-s0),0.,1.)
        return points[-1][1]

    def update(self,velocity,dt,displacement,*,motion_speed=None):
        motion=velocity if motion_speed is None else motion_speed
        if not all(math.isfinite(v) for v in (velocity,dt,displacement,motion)) or not 0<dt<=.10:
            raise ValueError('Finite fresh parking velocity-loop input required')
        self.filtered+=(1-math.exp(-dt/.035))*(velocity-self.filtered)
        if self.launch_position is None:self.launch_position=displacement
        if self.phase=='acquire':
            if displacement-self.launch_position>=.0015 and (motion>.012 or velocity>.025):
                self.phase='regulate';self.still=0.;self.trim=0.
                self.rolling_elapsed=0.
            else:
                self.acquisition_elapsed+=dt
                increase=self.launch_slew*max(0.,min(dt,self.acquisition_elapsed-.06))
                self.last_output=min(self.acquisition_ceiling,self.last_output+increase)
                return self.last_output
        self.still=self.still+dt if abs(motion)<.006 else 0.
        if self.still>.40:
            self.phase='acquire';self.attempts+=1;self.acquisition_elapsed=0.
            self.launch_position=displacement;self.last_output=self.launch_duty
            return self.last_output
        error=self.target-self.filtered
        if error>0:
            # Let the measured rolling effort take over before adding torque.
            error*=min(1.,self.rolling_elapsed/.12)
        self.rolling_elapsed+=dt
        feedforward=self.feedforward()
        if self.staging_ceiling is None or not (
                (self.last_output>=self.rolling_ceiling and error>0) or (self.last_output<=0 and error<0)):
            self.trim=clamp(self.trim+.30*error*dt,-.025,.025)
        request=feedforward+clamp(.30*error+self.trim,-.045,.045)
        self.last_output=clamp(request,max(0.,self.last_output-1.5*dt),
                              min(self.rolling_ceiling,self.last_output+.60*dt))
        return self.last_output


@dataclass(frozen=True)
class Pose:
    t: float
    x: float
    y: float
    h: float
    vx: float = 0.
    vy: float = 0.
    vh: float = 0.

    def finite(self):return all(math.isfinite(v) for v in asdict(self).values())
    def forward_speed(self):return self.vx*math.cos(self.h)+self.vy*math.sin(self.h)


@dataclass(frozen=True)
class Trial:
    id: str
    block: str
    pwm: str
    strategy: str
    speed_mps: float
    distance_m: float
    steering: float = 0.
    direction: int = -1
    repeat: int = 1
    measure_seconds: float = 3.
    start_variant: str = 'direct'
    regulator: str = 'legacy'
    hold_effort: float = 0.
    dither_amplitude: float = 0.
    stop_bias_m: float = 0.
    arc_radius_m: float = 0.
    arc_target_deg: float = 0.
    adaptive_parking: bool = False
    fast_parking_entry: bool = False

    def validate(self):
        if self.fast_parking_entry and (self.block,self.strategy,self.direction,self.steering,self.arc_target_deg,self.speed_mps)!=(
                'arc','arc_sweep',-1,-.80,90.,.20):
            raise ValueError('Fast parking entry is a bounded 20 cm/s reverse sweep')
        if self.adaptive_parking and (self.strategy!='arc_sweep' or self.direction!=-1
                or self.arc_target_deg!=90. or self.speed_mps!=.15 or not .72<=abs(self.steering)<=.86):
            raise ValueError('Adaptive parking uses bounded reverse steering at 15 cm/s')
        if self.block not in ('speed','distance','arc') or self.pwm not in ('coast','brake'):
            raise ValueError('Unknown trial type or PWM mode')
        if self.strategy not in ('velocity','approach','pulse','one_stop','arc_pair','arc_sweep') or self.direction not in (-1,1):
            raise ValueError('Invalid strategy or direction')
        if not self.id or not 0<self.speed_mps<=.25 or not .005<=self.distance_m<=(1.0 if self.block=='speed' else .85):
            raise ValueError('Bounded low-speed trial required')
        if not all(math.isfinite(x) for x in (self.speed_mps,self.distance_m,self.steering,self.measure_seconds)):
            raise ValueError('Finite trial required')
        if abs(self.steering)>(.86 if self.strategy in ('arc_pair','arc_sweep') else .4) or not .5<=self.measure_seconds<=5:
            raise ValueError('Trial exceeds initial characterisation range')
        if self.block!='arc' and self.steering!=0:raise ValueError('Steering belongs to arc trials')
        if self.block=='speed' and self.strategy!='velocity':raise ValueError('Speed trial strategy')
        if self.block!='speed' and self.strategy=='velocity':raise ValueError('Distance strategy required')
        if self.strategy == 'one_stop' and (self.block, self.pwm, self.direction, self.speed_mps) != ('distance', 'brake', -1, .15):
            raise ValueError('One-stop trials require straight reverse Drive/Brake at a 15 cm/s request')
        if self.strategy == 'arc_pair' and (self.block!='arc' or self.pwm!='brake' or
                not .4<=abs(self.steering)<=.86 or self.speed_mps not in (.12,.15) or
                (not self.arc_radius_m and not .10<=self.distance_m<=.18)):
            raise ValueError('Paired arcs require a bounded steering, speed and travel command')
        if self.strategy=='arc_sweep':
            if (self.block!='arc' or self.pwm!='brake' or (self.speed_mps not in (.12,.15) and not self.fast_parking_entry)
                    or not .4<=abs(self.steering)<=.86
                    or not .08<=self.arc_radius_m<=.25):
                raise ValueError('Steering sweep requires bounded steering, speed and curvature')
            if self.arc_target_deg==90.:
                if (self.speed_mps!=.12 and not self.loaded_arc) or not math.isclose(self.distance_m,self.arc_radius_m*math.pi/2):
                    raise ValueError('90-degree sweep requires a bounded speed request and a matching preview')
            elif self.arc_target_deg or not .10<=self.distance_m<=.18:
                raise ValueError('Fixed-distance sweep requires a bounded short arc')
        elif self.arc_radius_m and (self.strategy!='arc_pair' or abs(self.steering)!=.4 or self.speed_mps!=.12
                or not .20<=self.arc_radius_m<=.25 or self.distance_m!=self.arc_radius_m*math.pi/2):
            raise ValueError('Quarter turns require the measured steering condition and a 90 degree target')
        if self.arc_target_deg and self.strategy!='arc_sweep':
            raise ValueError('Custom heading target belongs to the steering sweep')
        if self.stop_bias_m not in (0., .004) or (self.stop_bias_m and self.strategy != 'one_stop'):
            raise ValueError('Stop bias is a bounded one-stop experiment')
        if self.start_variant not in ('direct','hold') or (self.block!='speed' and self.start_variant!='direct'):
            raise ValueError('Launch/hold comparison belongs to speed trials')
        if self.regulator not in ('legacy', 'position', 'rolling_hold') or (self.regulator != 'legacy' and
                (self.block, self.pwm, self.direction) != ('speed', 'brake', -1)):
            raise ValueError('Position creep is a reverse Drive/Brake speed experiment')
        if self.regulator == 'rolling_hold':
            if (self.start_variant != 'hold' or self.speed_mps != .15 or self.measure_seconds != 4.
                    or not .06 <= self.hold_effort <= .12 or self.dither_amplitude not in (0., .01)):
                raise ValueError('Invalid rolling-hold experiment bounds')
        elif self.hold_effort != 0. or self.dither_amplitude != 0.:
            raise ValueError('Hold effort and dither require rolling-hold control')
        return self

    @property
    def loaded_arc(self):
        return (self.strategy=='arc_sweep' and self.arc_target_deg==90. and (self.speed_mps==.15 or self.fast_parking_entry)
                and (abs(self.steering)>=.8 or self.adaptive_parking))


def schedule(blocks=('speed','distance'),*,speed_repeats=3,distance_repeats=5,arc_repeats=3,
             speeds=(.20,.15,.10),distances=(.020,.050,.100,.200),direction=-1):
    if not blocks or len(blocks)!=len(set(blocks)) or set(blocks)-{'speed','distance','arc'}:
        raise ValueError('Choose unique speed, distance and/or arc blocks')
    if any(type(n) is not int or not 1<=n<=10 for n in (speed_repeats,distance_repeats,arc_repeats)):
        raise ValueError('Repeat counts must be 1..10')
    out=[]
    for block in blocks:
        repeats={'speed':speed_repeats,'distance':distance_repeats,'arc':arc_repeats}[block]
        for rep in range(1,repeats+1):
            values=list(speeds if block=='speed' else distances if block=='distance' else (-.25,.25,-.40,.40))
            if rep%2==0:values.reverse()
            for i,value in enumerate(values):
                variants=['coast','brake'] if block=='speed' else ['approach','pulse'] if block=='distance' else ['approach']
                if (rep+i)%2==0:variants.reverse()
                for variant in variants:
                    trial=Trial(id=f'{block}-r{rep:02d}-{value:+.3f}-{variant}-d{direction:+d}',block=block,
                        pwm=variant if block=='speed' else 'brake',
                        strategy='velocity' if block=='speed' else variant,
                        speed_mps=value if block=='speed' else .15,
                        distance_m=.85 if block=='speed' else value if block=='distance' else .12,
                        steering=value if block=='arc' else 0.,direction=direction,repeat=rep)
                    out.append(trial.validate())
    return out


def low_speed_followup(repeats=3,speeds=(.10,.08,.06,.04,.02)):
    if type(repeats) is not int or not 1<=repeats<=10:raise ValueError('Low-speed repeats must be 1..10')
    out=[]
    for rep in range(1,repeats+1):
        values=list(speeds)
        if rep%2==0:values.reverse()
        for i,v in enumerate(values):
            variants=['direct','hold'] if (rep+i)%2 else ['hold','direct']
            for variant in variants:
                out.append(Trial(f'creep-r{rep:02d}-{v:.3f}-{variant}','speed','brake','velocity',v,1.,
                    repeat=rep,measure_seconds=5.,start_variant=variant).validate())
    return out


def rolling_stop_schedule(repeats):
    if not 1 <= repeats <= 3:
        raise ValueError('Rolling-stop repeats must be 1..3')
    conditions = ((.30, 0.), (.45, .004), (.45, 0.), (.30, .004))
    return [Trial(f'one-stop-r{repeat:02d}-{distance:.3f}-bias{bias*1000:.0f}mm',
                  'distance', 'brake', 'one_stop', .15, distance, repeat=repeat,
                  stop_bias_m=bias).validate()
            for repeat in range(1, repeats + 1)
            for distance, bias in (conditions if repeat % 2 else reversed(conditions))]


def paired_arc_schedule(max_steering, speed, target_deg=0., tight_speed=None):
    # Shorten the tighter arcs to leave real clearance for the trailing marker
    # through the continuation in the independent geometric preview.
    settings = ((.40,.16),(.48,.155),(.56,.15),(.64,.14),(.72,.125),(.80,.11),(.86,.10))
    def estimated_radius(steering):
        # Anchor the preview to the measured ±0.40 quarter-turn radii.
        reference=.225 if steering>0 else .228
        return reference*math.tan(math.radians(16))/math.tan(math.radians(abs(steering)*40))
    rows=[]
    for level,distance in settings:
        if level>max_steering:break
        for steering in (level,-level):
            radius=estimated_radius(steering)
            travel=radius*math.radians(target_deg) if target_deg else distance
            loaded=tight_speed is not None and level>=.8
            prefix='arc-sweep-90-loaded' if loaded else 'arc-sweep-90' if target_deg else 'arc-sweep'
            for direction in (-1,1):
                rows.append(Trial(f'{prefix}-{steering:+.2f}-{direction:+d}', 'arc', 'brake', 'arc_sweep',
                                  tight_speed if loaded else speed,travel,steering,direction,
                                  arc_radius_m=radius,arc_target_deg=target_deg).validate())
    return rows


def sweep_radius_bounds(trial):
    # The ±0.40 result anchors the largest expected radius. The small-radius
    # end is deliberately broad until the higher steering settings are measured.
    return (max(.065,.66*trial.arc_radius_m),.25)


def quarter_arc_schedule():
    return [Trial(f'quarter-turn-{steering:+.2f}-{direction:+d}', 'arc', 'brake', 'arc_pair',
                  .12, radius*math.pi/2, steering, direction, arc_radius_m=radius).validate()
            for steering,radius in ((.40,.225),(-.40,.220)) for direction in (-1,1)]


@dataclass(frozen=True)
class Primitive:
    start: Pose
    length: float
    direction: int
    curvature: float = 0.

    def point(self,s):
        q=self.direction*s;h=self.start.h;k=self.curvature
        if abs(k)<1e-8:x,y=self.start.x+q*math.cos(h),self.start.y+q*math.sin(h)
        else:x,y=self.start.x+(math.sin(h+k*q)-math.sin(h))/k,self.start.y-(math.cos(h+k*q)-math.cos(h))/k
        return Pose(self.start.t,x,y,wrap(h+k*q))

    def project(self,p):
        dx,dy=p.x-self.start.x,p.y-self.start.y;c,s=math.cos(self.start.h),math.sin(self.start.h)
        x,y=c*dx+s*dy,-s*dx+c*dy;k=self.curvature
        distance=x if abs(k)<1e-8 else math.atan2(k*x,1-k*y)/k
        progress=self.direction*distance;target=self.point(progress)
        lateral=-(p.x-target.x)*math.sin(target.h)+(p.y-target.y)*math.cos(target.h)
        return progress,lateral,wrap(p.h-target.h)


@dataclass(frozen=True)
class Settings:
    maximum_duty: float = .60
    endpoint_tolerance_m: float = .003
    brake_delay_s: float = .05
    braking_deceleration_mps2: float = .8
    maximum_speed_mps: float = .35
    maximum_trial_s: float = 18.
    acquisition_timeout_s: float = 4.
    settle_s: float = .40
    maximum_pulses: int = 4
    pulse_distance_m: float = .015
    wheelbase_m: float = .104
    steering_scale_rad: float = math.radians(40)

    def validate(self):
        for k,v in asdict(self).items():
            if not math.isfinite(v) or v<=0:raise ValueError('Positive finite setting: '+k)
        if not .54<=self.maximum_duty<=.65 or not .001<=self.endpoint_tolerance_m<=.01:
            raise ValueError('Initial power/precision bounds exceeded')
        if not .1<=self.braking_deceleration_mps2<=2. or not .01<=self.brake_delay_s<=.12:
            raise ValueError('Bounded provisional stopping hypothesis required')
        if type(self.maximum_pulses) is not int or not 1<=self.maximum_pulses<=8:
            raise ValueError('Bounded pulse count required')
        return self


class MotionController:
    def __init__(self,trial,start,settings=None,*,launch_hold_ceiling=None,predict_arc_stop=False,soft_launch=False,
                 parking_leg=None):
        self.trial=trial.validate();self.cfg=(settings or Settings()).validate()
        if not start.finite():raise ValueError('Finite start pose required')
        k=-math.tan(trial.steering*self.cfg.steering_scale_rad)/self.cfg.wheelbase_m
        if trial.arc_radius_m:
            k=math.copysign(1/trial.arc_radius_m,k)
        self.path=Primitive(start,trial.distance_m,trial.direction,k)
        self.target=self.path.point(trial.distance_m)
        self.phase='acquire';self.began=start.t;self.previous=None;self.reason=None;self.stop_reason=None
        if launch_hold_ceiling is not None and (not trial.loaded_arc or launch_hold_ceiling not in (.22,.24)):
            raise ValueError('Launch hold requires a loaded arc and a calibrated test ceiling')
        self.parking_leg=parking_leg
        if parking_leg is not None:
            if not trial.loaded_arc or trial.pwm!='brake':
                raise ValueError('Calibrated parking effort requires a loaded Drive/Brake arc')
            self.loop=ParkingDutyController(trial.speed_mps,parking_leg,launch_hold_ceiling=launch_hold_ceiling)
        else:
            self.loop=PrecisionVelocity(trial.pwm,trial.speed_mps,.24 if trial.loaded_arc else self.cfg.maximum_duty,
                loaded=trial.loaded_arc,acquisition_ceiling=launch_hold_ceiling,soft_launch=soft_launch)
        self.launch_hold_ceiling=launch_hold_ceiling;self.launch_plateau_since=None
        if predict_arc_stop and not trial.loaded_arc:raise ValueError('Predictive stop requires a loaded heading-target arc')
        self.predict_arc_stop=predict_arc_stop
        self.progress_marker=0.;self.progress_time=None
        self.hold_since=None;self.prime_band_since=None
        self.motion_since=self.band_since=self.measure_start=self.braked_at=self.rest_since=None
        self.pulse_start=0.;self.pulses=1;self.acquisition_start=start.t
        self.pulse_end=min(trial.distance_m,max(self.cfg.pulse_distance_m,trial.distance_m-.025)) if trial.strategy=='pulse' else trial.distance_m
        self.creep = None
        self.stop_observer = None
        self.local_stop_observer = None
        self.distance_observation=start
        self.observed_travel=0.
        self.sweep=trial.strategy=='arc_sweep'
        self.quarter=bool(trial.arc_radius_m and not self.sweep)
        self.angle_target=math.pi/2 if self.quarter else math.radians(trial.arc_target_deg)
        if trial.arc_target_deg:
            self.sweep_radius_bounds=sweep_radius_bounds(trial)
        if trial.strategy in ('one_stop','arc_pair','arc_sweep'):
            from parking_creep_shadow import PositionMotionObserver
            self.stop_observer = PositionMotionObserver()
            self.local_stop_observer = PositionMotionObserver()
        if trial.regulator == 'position':
            from parking_creep_pilot import CreepTrialControl
            self.creep = CreepTrialControl()
        elif trial.regulator == 'rolling_hold':
            from parking_rolling_hold import RollingHoldControl
            self.creep = RollingHoldControl()

    def stop(self,reason,now):
        if self.phase not in ('brake','done'):
            self.phase='brake';self.braked_at=now;self.reason=self.stop_reason=reason;self.rest_since=None

    def endpoint_result(self,remaining):
        if abs(remaining)<=self.cfg.endpoint_tolerance_m:return 'measurement_complete'
        return 'endpoint_overshoot' if remaining<0 else 'endpoint_short'

    def step(self,pose,now,*,reverse_confirmed=None,local_motion=None,local_travel_m=None):
        if not pose.finite() or not math.isfinite(now):raise ValueError('Nonfinite motion input')
        if self.previous is not None and not 0<now-self.previous<=.10:raise ValueError('Control deadline missed')
        dt=.02 if self.previous is None else now-self.previous;self.previous=now
        s,lateral,heading=self.path.project(pose);v=self.trial.direction*pose.forward_speed()
        yaw_rate=pose.vh
        if local_motion is not None:
            v=self.trial.direction*local_motion.forward_speed()
            yaw_rate=local_motion.vh
        if self.sweep:
            previous=self.distance_observation
            if pose.t>previous.t:
                tangent=previous.h+wrap(pose.h-previous.h)/2
                self.observed_travel+=self.trial.direction*((pose.x-previous.x)*math.cos(tangent)+(pose.y-previous.y)*math.sin(tangent))
                self.distance_observation=pose
            s=self.observed_travel
        remaining=self.trial.distance_m-s
        if self.quarter or self.sweep:
            turn=wrap(pose.h-self.path.start.h)*math.copysign(1.,self.trial.direction*self.path.curvature)
        if self.angle_target:
            radius=self.trial.arc_radius_m
            if self.sweep and turn>=math.radians(8) and s>.01:
                radius=clamp(s/turn,*self.sweep_radius_bounds)
                expected=Primitive(self.path.start,s,self.trial.direction,math.copysign(1/radius,self.path.curvature)).point(s)
                lateral=math.hypot(pose.x-expected.x,pose.y-expected.y)
            remaining=(self.angle_target-turn)*radius
        steer=self.trial.steering
        if self.trial.block!='arc':
            delta=-self.trial.direction*1.0*heading-4.0*lateral
            steer=clamp(-delta/self.cfg.steering_scale_rad,-.14,.14)
        # Keep the arc steering through braking; neutralise only after rest.
        row=dict(t=now,phase=self.phase,progress_m=s,remaining_m=remaining,
            lateral_m=lateral,heading_error_rad=heading,directed_speed_mps=v,
            target_pose=asdict(self.target),target_purpose='heading_endpoint' if self.trial.arc_target_deg else 'curvature_preview' if self.sweep else 'hard_distance_limit' if self.trial.block=='speed' else 'endpoint',
            pulses=self.pulses,brake=True,duty=0.,steering=steer)
        if self.phase=='done':return dict(row,phase='done',reason=self.reason)
        if now-self.began>self.cfg.maximum_trial_s:self.stop('trial_timeout',now)
        if (v<-.04 if reverse_confirmed is None else reverse_confirmed) or s<-.025:self.stop('wrong_direction',now)
        if abs(v)>self.cfg.maximum_speed_mps:self.stop('overspeed',now)
        if self.sweep:
            turn_limit=max(math.radians(100),self.angle_target+math.radians(8)) if self.angle_target else math.radians(95)
            if abs(lateral)>.08 or not math.radians(-12)<=turn<=turn_limit:self.stop('path_departure',now)
        elif abs(lateral)>.08 or abs(heading)>math.radians(25):self.stop('path_departure',now)
        if self.quarter or self.sweep:
            row['arc_heading_progress_deg']=math.degrees(turn)
        if self.quarter:
            if s>=self.trial.distance_m+.04:self.stop('arc_travel_limit',now)
        elif self.angle_target and s>=self.sweep_radius_bounds[1]*self.angle_target+.04:
            self.stop('arc_travel_limit',now)
        if self.creep is not None:
            return self.creep.step(self, pose, row)
        stop_observation = None
        if self.stop_observer is not None:
            if not 0 <= now - pose.t <= .12:
                self.stop('otos_stale', now)
            stop_observation = self.stop_observer.update(pose.t,s)
            if local_motion is not None:
                stop_observation=self.local_stop_observer.update(local_motion.t,local_travel_m)
            else:
                self.local_stop_observer.rows.clear()
            row['position_speed_mps'] = stop_observation['velocity_mps']
        if self.trial.loaded_arc:
            if self.progress_time is None or s>=self.progress_marker+.002:
                self.progress_marker=s;self.progress_time=now
            measured_speed=v if local_motion is not None else max(v,stop_observation['velocity_mps'] or 0.)
            if measured_speed>.24:self.stop('overspeed',now)
            if self.launch_hold_ceiling is None:
                if self.loop.last_output>=.22 and now-self.progress_time>1.5:self.stop('arc_stall',now)
            else:
                motion=stop_observation['velocity_mps'] or 0.
                on_plateau=(self.loop.phase=='acquire' and self.loop.last_output>=self.launch_hold_ceiling
                            and not (motion>.012 and s>.0005))
                if not on_plateau:self.launch_plateau_since=None
                elif self.launch_plateau_since is None:self.launch_plateau_since=now
                row['launch_plateau_elapsed_s']=0. if self.launch_plateau_since is None else now-self.launch_plateau_since
                if row['launch_plateau_elapsed_s']>=.35:self.stop('arc_stall',now)
        if self.phase!='brake':
            if self.trial.block!='speed' and self.loop.phase=='regulate':self.phase='travel'
            if now-self.acquisition_start>self.cfg.acquisition_timeout_s and self.phase=='acquire':
                self.stop('no_motion_or_unsettled_speed',now)
            if self.trial.block=='speed':
                if self.trial.start_variant=='hold' and self.hold_since is None:
                    self.phase='prime'
                    if self.loop.phase=='regulate' and abs(v-.15)<=.03:
                        if self.prime_band_since is None:self.prime_band_since=now
                        if now-self.prime_band_since>=.25:
                            self.hold_since=now;self.band_since=None
                    else:self.prime_band_since=None
                    if now-self.began>7:self.stop('hold_entry_not_acquired',now)
                    if s>=self.trial.distance_m-.03:self.stop('distance_limit',now)
                    if self.phase!='brake' and self.hold_since is None:
                        self.loop.target=.15;duty=self.loop.update(v,dt,max(0.,s))
                        return dict(row,phase='prime',brake=False,duty=self.trial.direction*duty,
                            requested_speed_mps=.15,velocity_phase=self.loop.phase,speed_start_variant='hold',reason=None)
                if self.loop.phase=='regulate' and self.phase!='brake':
                    self.phase='regulate'
                    if abs(v-self.trial.speed_mps)<=max(.015,.2*self.trial.speed_mps):
                        if self.band_since is None:self.band_since=now
                        if now-self.band_since>=.25 and self.measure_start is None:self.measure_start=now
                    else:self.band_since=None
                    if self.measure_start is None and now-(self.hold_since if self.hold_since is not None else self.began)>7:self.stop('speed_not_settled',now)
                if self.measure_start is not None:
                    self.phase='measure'
                    if now-self.measure_start>=self.trial.measure_seconds:self.stop('measurement_complete',now)
                if s>=self.trial.distance_m-.03:self.stop('distance_limit',now)
            else:
                brake_speed = max(0., v)
                if stop_observation is not None and local_motion is None:
                    observed_speed = stop_observation['velocity_mps']
                    brake_speed = max(brake_speed, observed_speed or 0.)
                stop_travel = brake_speed*self.cfg.brake_delay_s+brake_speed**2/(2*self.cfg.braking_deceleration_mps2)
                if stop_observation is not None:
                    observed_speed = stop_observation['velocity_mps']
                    weight = 0.
                    if stop_observation['moving']:
                        # v12 measured 6.4–8.2 mm at 17–18.2 cm/s. Fade to the
                        # conservative lead outside that neighbourhood or when
                        # the two OTOS speed estimates disagree substantially.
                        weight = min(clamp((observed_speed-.08)/.04,0.,1.),
                                     clamp((.22-observed_speed)/.03,0.,1.),
                                     clamp((.06-abs(observed_speed-v))/.035,0.,1.))
                        measured_lead = (.045 + dt/2)*observed_speed + self.trial.stop_bias_m
                        stop_travel += weight*(measured_lead-stop_travel)
                    row.update(empirical_stop_lead_qualified=weight>=.999,
                               empirical_stop_lead_weight=weight,stop_bias_m=self.trial.stop_bias_m)
                if self.predict_arc_stop:
                    signed_rate=yaw_rate*math.copysign(1.,self.trial.direction*self.path.curvature)
                    qualified=.08<=brake_speed<=.18 and .65<=signed_rate<=1.45
                    row['arc_stop_prediction_qualified']=qualified
                    if qualified:
                        travel=.031*brake_speed
                        yaw=.055*yaw_rate
                        mid_heading=pose.h+yaw/2
                        row['arc_predicted_rest_pose']=dict(x=pose.x+self.trial.direction*travel*math.cos(mid_heading),
                            y=pose.y+self.trial.direction*travel*math.sin(mid_heading),h=wrap(pose.h+yaw))
                        # Half a control interval compensates sampling the
                        # threshold on discrete ticks. The pose estimate itself
                        # still predicts the physical stop from this tick.
                        stop_travel=(.055+dt/2)*signed_rate*radius
                    elif local_motion is not None and signed_rate>=.65:
                        stop_travel=max(stop_travel,(.055+dt/2)*signed_rate*radius)
                row['stopping_hypothesis_m']=stop_travel
                brake_remaining=remaining if self.angle_target else self.pulse_end-s
                if brake_remaining<=max(.0005,stop_travel):self.stop('endpoint_brake',now)
        if self.phase=='brake':
            still = stop_observation['quiet'] if stop_observation is not None else abs(v)<.008
            if still:
                if self.rest_since is None:self.rest_since=now
            else:self.rest_since=None
            settled=self.rest_since is not None and now-self.rest_since>=self.cfg.settle_s
            if settled:
                if (self.trial.block!='speed' and self.stop_observer is None and self.reason=='endpoint_brake'
                        and remaining>self.cfg.endpoint_tolerance_m and self.pulses<self.cfg.maximum_pulses):
                    self.pulses+=1;self.phase='acquire';self.acquisition_start=now;self.pulse_start=s
                    self.pulse_end=min(self.trial.distance_m,s+self.cfg.pulse_distance_m)
                    self.loop=PrecisionVelocity(self.trial.pwm,min(.08,self.trial.speed_mps),self.cfg.maximum_duty)
                    self.rest_since=None
                else:
                    if self.reason=='endpoint_brake':
                        self.reason=self.endpoint_result(remaining)
                    self.phase='done'
            elif now-self.braked_at>3.:self.phase='done';self.reason='rest_not_confirmed'
            return dict(row,phase=self.phase,reason=self.reason)
        request=self.trial.speed_mps
        if self.trial.block!='speed' and self.stop_observer is None:
            remaining_to_pulse=max(0.,self.pulse_end-s)
            request=min(request,max(.025,math.sqrt(2*.35*remaining_to_pulse)))
        if self.parking_leg is not None:
            request=min(request,.12+.03*clamp((remaining-.015)/.035,0.,1.))
            if self.trial.fast_parking_entry:
                request=min(self.trial.speed_mps, request+.05*clamp((remaining-.035)/.035,0.,1.))
        elif self.trial.fast_parking_entry:
            request=min(request,.15+.05*clamp((remaining-.035)/.035,0.,1.))
        self.loop.target=request
        motion_speed=(stop_observation['velocity_mps'] or 0.) if self.trial.loaded_arc else None
        feedback=(v if local_motion is not None else max(v,motion_speed) if self.trial.loaded_arc and motion_speed>.006 else
                  motion_speed if self.trial.loaded_arc and self.parking_leg is None else v)
        duty=self.loop.update(feedback,dt,max(0.,s-self.pulse_start),motion_speed=motion_speed)
        return dict(row,phase=self.phase,brake=False,duty=self.trial.direction*duty,
                    requested_speed_mps=request,velocity_phase=self.loop.phase,start_attempts=self.loop.attempts,reason=None)


def optical_endpoint(trial,start,end,target):
    """Independent stationary measurements; never changes the control target."""
    if not all(p.finite() for p in (start,end,target)):raise ValueError('Finite endpoint poses')
    c,s=math.cos(start.h),math.sin(start.h)
    if trial.block=='speed':
        dx,dy=end.x-start.x,end.y-start.y
        return dict(target_pose=None,start_pose=asdict(start),end_pose=asdict(end),
            observed_along_m=dx*c+dy*s,observed_lateral_m=-dx*s+dy*c,
            error_heading_rad=wrap(end.h-start.h),error_xy_m=None,error_along_m=None,
            error_lateral_m=None,within_5mm=None,distance_goal=False,
            qualification='Velocity experiment: the lane limit is not a commanded endpoint')
    dx,dy=end.x-target.x,end.y-target.y
    sweep=trial.strategy=='arc_sweep'
    return dict(target_pose=asdict(target),start_pose=asdict(start),end_pose=asdict(end),
        error_along_m=dx*c+dy*s,error_lateral_m=-dx*s+dy*c,
        error_xy_m=math.hypot(dx,dy),error_heading_rad=wrap(end.h-target.h),
        within_5mm=None if sweep else math.hypot(dx,dy)<=.005,distance_goal=not sweep,
        qualification='Arc sweep. Position disagreement measures curvature-preview residual.' if sweep else
            'Optical stationary endpoint disagreement; reference uncertainty is separate')


class RecordedPathReturn:
    """Arc-length pursuit with fixed lookahead and a terminal heading tangent."""
    def __init__(self,points,home,*,wheelbase=.104,scale=math.radians(40),direction=1,lookahead=.18,
                 maximum_speed=.20):
        if direction not in (-1,1):raise ValueError('Signed return direction')
        self.points=[]
        for x,y in points:
            if not self.points or math.hypot(x-self.points[-1][0],y-self.points[-1][1])>1e-6:self.points.append((x,y))
        self.home=home;self.wheelbase=wheelbase;self.scale=scale;self.direction=direction;self.lookahead=lookahead
        self.maximum_speed=maximum_speed
        if not self.points:raise ValueError('A measured geometric return path is required')
        self.lengths=[0.]
        for a,b in zip(self.points,self.points[1:]):self.lengths.append(self.lengths[-1]+math.dist(a,b))
        self.progress=0.

    def step(self,pose):
        distance=math.hypot(pose.x-self.home.x,pose.y-self.home.y)
        if distance<.008:return dict(done=True,distance_m=distance,steering=0.,speed_mps=0.)
        along=self.direction*((self.home.x-pose.x)*math.cos(self.home.h)+(self.home.y-pose.y)*math.sin(self.home.h))
        if along<-.015:raise ValueError('Return path lies behind forward direction')
        candidates=[]
        for i,(a,b) in enumerate(zip(self.points,self.points[1:])):
            dx,dy=b[0]-a[0],b[1]-a[1];l2=dx*dx+dy*dy
            f=clamp(((pose.x-a[0])*dx+(pose.y-a[1])*dy)/l2,0.,1.)
            progress=self.lengths[i]+f*math.sqrt(l2)
            if progress>=self.progress-.04:candidates.append((math.hypot(pose.x-a[0]-f*dx,pose.y-a[1]-f*dy),progress))
        if candidates:self.progress=max(self.progress,min(candidates)[1])
        target=self.progress+self.lookahead
        if target>=self.lengths[-1]:
            extra=target-self.lengths[-1]
            x=self.home.x+self.direction*extra*math.cos(self.home.h)
            y=self.home.y+self.direction*extra*math.sin(self.home.h)
        else:
            i=next(i for i in range(len(self.lengths)-1) if self.lengths[i+1]>=target)
            f=(target-self.lengths[i])/(self.lengths[i+1]-self.lengths[i]);a,b=self.points[i:i+2]
            x,y=a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1])
        dx,dy=x-pose.x,y-pose.y
        local_y=-math.sin(pose.h)*dx+math.cos(pose.h)*dy
        steer=clamp(-math.atan2(2*self.wheelbase*local_y,max(.0025,dx*dx+dy*dy))/self.scale,-.45,.45)
        return dict(done=False,distance_m=distance,goal_along_m=along,progress_m=self.progress,
            steering=steer,speed_mps=min(self.maximum_speed,max(.06,max(0.,along)*.9)),lookahead_m=self.lookahead)


def alignment_path(start,goal,direction,*,spacing=.008,maximum_curvature=3.):
    """Cubic Hermite staging route with signed endpoint tangents; no driving."""
    length=math.hypot(goal.x-start.x,goal.y-start.y)
    if direction not in (-1,1) or length<.015:raise ValueError('A signed alignment route needs room')
    if direction*((goal.x-start.x)*math.cos(start.h)+(goal.y-start.y)*math.sin(start.h))<=.01:
        raise ValueError('Alignment target is outside the selected travel direction')
    a=(start.x,start.y);b=(goal.x,goal.y)
    u=(direction*length*math.cos(start.h),direction*length*math.sin(start.h))
    v=(direction*length*math.cos(goal.h),direction*length*math.sin(goal.h))
    out=[]
    for i in range(max(20,math.ceil(length/spacing))+1):
        t=i/max(20,math.ceil(length/spacing));t2=t*t;t3=t2*t
        xy=[(2*t3-3*t2+1)*a[j]+(t3-2*t2+t)*u[j]+(-2*t3+3*t2)*b[j]+(t3-t2)*v[j] for j in (0,1)]
        d=[(6*t2-6*t)*a[j]+(3*t2-4*t+1)*u[j]+(-6*t2+6*t)*b[j]+(3*t2-2*t)*v[j] for j in (0,1)]
        dd=[(12*t-6)*a[j]+(6*t-4)*u[j]+(-12*t+6)*b[j]+(6*t-2)*v[j] for j in (0,1)]
        norm=math.hypot(*d)
        if norm<1e-6 or abs(d[0]*dd[1]-d[1]*dd[0])/norm**3>maximum_curvature:raise ValueError('Alignment curvature exceeds the slow staging bound')
        out.append(Pose(start.t,*xy,wrap(math.atan2(d[1],d[0])+(math.pi if direction<0 else 0))))
    return out
