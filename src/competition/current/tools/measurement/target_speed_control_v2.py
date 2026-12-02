"""Experimental causal forward-speed control, independent of hardware ownership.

The shared reader already reports rear-axle PVA after firmware mounting/scale
correction. No second offset, scale, optical position or bus read is applied.
"""
import math

from target_speed_control import TargetSpeedController,forward_speed


def validate_profile(p):
    for name,lo,hi in [('acceleration_feedforward',0.,.06),('acceleration_filter_tau_s',.05,.3),
        ('launch_duty',.53,.56),('launch_max_s',.05,.30),('launch_release_mps',.05,.20),
        ('velocity_consistency_tau_s',.1,.5),('velocity_consistency_limit_mps',.01,.08)]:
        value=p.get(name)
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or not lo<=value<=hi:
            raise ValueError('Invalid revision-2 parameter: '+name)


class PositionConsistentVelocity:
    """High-pass reported velocity plus low-pass position derivative in world XY.

    Half a reported-velocity increment brings an interval displacement estimate
    to its end time for constant acceleration. Only new source timestamps update
    the observer. Correction is bounded; this is not an OTOS-failure detector.
    """
    def __init__(self,tau,limit):
        self.tau=tau;self.limit=limit;self.previous=None;self.velocity=None

    def update(self,sample):
        current=(sample.t,sample.x,sample.y,sample.vx,sample.vy)
        if not all(math.isfinite(x) for x in current):raise ValueError('Finite OTOS PVA required')
        if self.previous is None:self.previous=current;self.velocity=(sample.vx,sample.vy)
        else:
            dt=sample.t-self.previous[0]
            if dt<0:raise ValueError('OTOS time regressed')
            if dt>0:
                if dt>.12:raise ValueError('OTOS source gap exceeds feedback deadline')
                alpha=math.exp(-dt/self.tau);updated=[]
                for axis in (0,1):
                    raw=current[3+axis];delta_v=raw-self.previous[3+axis]
                    prediction=self.velocity[axis]+delta_v
                    end_velocity=(current[1+axis]-self.previous[1+axis])/dt+.5*delta_v
                    estimate=alpha*prediction+(1-alpha)*end_velocity
                    updated.append(max(raw-self.limit,min(raw+self.limit,estimate)))
                self.velocity=tuple(updated);self.previous=current
        h=math.radians(sample.h)
        return self.velocity[0]*math.cos(h)+self.velocity[1]*math.sin(h)


class TargetSpeedControllerV2(TargetSpeedController):
    def __init__(self,profile,target_mps,started):
        validate_profile(profile);super().__init__(profile,target_mps,started)
        self.started=started;self.launch_done=False;self.acceleration=0.
        self.observer=PositionConsistentVelocity(profile['velocity_consistency_tau_s'],profile['velocity_consistency_limit_mps'])

    def set_target(self,target_mps):
        # Reusable state for later continuous paths. Zero requests a reference
        # ramp down then zero duty; the caller still owns physical braking.
        if not math.isfinite(target_mps) or (target_mps!=0 and not self.p.get('minimum_target_mps',.70)<=target_mps<=self.p['maximum_target_mps']):
            raise ValueError('Target outside configured forward range')
        self.target=target_mps
        if target_mps==0:self.launch_done=True

    def step(self,sample,now):
        dt=now-self.previous
        if not math.isfinite(dt) or not 0<=dt<=.12:raise ValueError('Speed control deadline missed')
        if not math.isfinite(now) or not math.isfinite(sample.t) or not -.01<=now-sample.t<=.12:
            raise ValueError('Fresh OTOS feedback required')
        raw=forward_speed(sample)
        if not math.isfinite(raw):raise ValueError('Finite speed required')
        fresh=self.sensor_t is None or sample.t>self.sensor_t
        if self.sensor_t is not None and sample.t<self.sensor_t:raise ValueError('OTOS time regressed')
        measured=self.observer.update(sample)
        if self.filtered is None:self.filtered=measured
        elif fresh:self.filtered+=(1-math.exp(-(sample.t-self.sensor_t)/self.p['filter_tau_s']))*(measured-self.filtered)
        if fresh:self.sensor_t=sample.t
        previous_ref=self.reference;delta=self.target-self.reference
        limit=self.p['acceleration_mps2'] if delta>=0 else self.p['deceleration_mps2']
        self.reference+=max(-limit*dt,min(limit*dt,delta))
        ref_accel=(self.reference-previous_ref)/dt if dt else 0.
        self.acceleration+=(1-math.exp(-dt/self.p['acceleration_filter_tau_s']))*(ref_accel-self.acceleration)
        ff=self.feedforward(self.reference)
        accel_ff=self.p['acceleration_feedforward']*self.acceleration if self.reference>0 else 0.
        error=self.reference-self.filtered
        candidate=max(-self.p['integrator_limit'],min(self.p['integrator_limit'],
            self.integral+(self.p['ki']*error*dt if fresh else 0.)))
        correction=max(-self.p['correction_limit'],min(self.p['correction_limit'],self.p['kp']*error+candidate))
        requested=ff+accel_ff+correction
        elapsed=now-self.started
        if elapsed>=self.p['launch_max_s'] or measured>=self.p['launch_release_mps']:self.launch_done=True
        launch=bool(not self.launch_done and self.target>0 and self.reference>0)
        if launch:requested=max(requested,self.p['launch_duty'])
        if self.reference<=1e-12 and self.target==0:requested=0.;candidate=0.;self.integral=0.
        bounded=max(0.,min(self.p['maximum_duty'],requested))
        # Initial jump stays inside the observed breakaway region. Subsequent
        # output changes, including release of launch assist, remain slew-limited.
        base=max(self.duty,self.p['launch_duty'] if launch else 0.) if self.duty==0 else self.duty
        change=self.p['duty_slew_per_s']*dt
        applied=max(0.,min(self.p['maximum_duty'],max(base-change,min(base+change,bounded))))
        saturated=(error>0 and applied<requested-1e-9) or (error<0 and applied>requested+1e-9)
        if not saturated:self.integral=candidate
        self.duty=applied;self.previous=now
        return dict(target_mps=self.target,ramped_target_mps=self.reference,measured_forward_mps=raw,
            feedback_forward_mps=measured,velocity_consistency_correction_mps=measured-raw,
            filtered_forward_mps=self.filtered,feedforward_duty=ff,acceleration_feedforward_duty=accel_ff,
            integral_duty=self.integral,requested_duty=requested,applied_duty=applied,error_mps=error,
            saturated=saturated,launch_assist=launch,feedback_t=sample.t,feedback_age_s=now-sample.t,
            fresh_feedback=fresh,control_revision=2)
