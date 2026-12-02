"""Causal OTOS-feedback speed controller; no device, network or actuator imports.

Returns duty requests to the existing latched optical watchdog. This is an
experimental forward controller for Pololu #4841, not a production profile.
"""
import hashlib
import json
import math
from pathlib import Path


def forward_speed(sample):
    h=math.radians(sample.h)
    return sample.vx*math.cos(h)+sample.vy*math.sin(h)


def health(sample, now, diagnostic, *, maximum_age=.12, diagnostic_age=.30,allow_integrated_tilt_warning=False,allow_optical_tracking_recovery=False):
    if sample is None:return 'speed_otos_missing'
    values=[sample.t,sample.x,sample.y,sample.h,sample.vx,sample.vy,sample.vh,now]
    if not all(math.isfinite(v) for v in values):return 'speed_otos_nonfinite'
    if not -.01<=now-sample.t<=maximum_age:return 'speed_otos_stale'
    if diagnostic is None:return 'speed_otos_diagnostic_missing'
    t,status=diagnostic
    if not math.isfinite(t) or not -.01<=now-t<=diagnostic_age:return 'speed_otos_diagnostic_stale'
    # Only the separate recovery-enabled fusion pilot may route an optical
    # warning to its translation quarantine. Hardware errors remain fatal.
    mask=0xc3
    if allow_integrated_tilt_warning:mask&=~1
    if allow_optical_tracking_recovery:mask&=~2
    if status&mask:return 'speed_otos_status_fault'
    return None


def load_profile(path,*,allow_extended_curve=False,allow_extended_160=False,allow_extended_170=False,allow_extended_180=False,allow_extended_220=False):
    path=Path(path);raw=path.read_bytes();p=json.loads(raw)
    if p['format']!='carltron-target-speed-v1':raise ValueError('Unknown speed profile')
    extended=allow_extended_curve and p.get('operating_scope')=='curve-pilot-1.4-1.5'
    extended160=allow_extended_160 and p.get('operating_scope')=='curve-pilot-1.6'
    extended170=allow_extended_170 and p.get('operating_scope')=='curve-pilot-1.7'
    extended180=allow_extended_180 and p.get('operating_scope')=='curve-pilot-1.8'
    extended220=allow_extended_220 and p.get('operating_scope')=='curve-pilot-2.2-wide'
    points=p['feedforward_speed_duty']
    if len(points)<3 or any(len(row)!=2 or not all(math.isfinite(v) for v in row) for row in points):
        raise ValueError('Finite speed/duty pairs required')
    if points[0][0]!=0 or any(b[0]<=a[0] or b[1]<a[1] for a,b in zip(points,points[1:])):
        raise ValueError('Monotone speed/duty table required')
    for name,low,high in [('acceleration_mps2',.1,2.),('deceleration_mps2',.1,3.),
        ('kp',0.,.4),('ki',0.,.5),('integrator_limit',0.,.10),('correction_limit',.01,.10),
        ('filter_tau_s',.01,.10),('maximum_target_mps',.7,2.2 if extended220 else 1.8 if extended180 else 1.7 if extended170 else 1.6 if extended160 else 1.5 if extended else 1.3),('maximum_duty',.55,1. if extended220 else .85 if extended170 or extended180 else .80 if extended or extended160 else .75),
        ('duty_slew_per_s',.1,3.)]:
        v=p[name]
        if not isinstance(v,(float,int)) or isinstance(v,bool) or not math.isfinite(v) or not low<=v<=high:
            raise ValueError('Invalid speed parameter: '+name)
    if not .4<=points[0][1]<=.53 or points[-1][1]>p['maximum_duty'] or points[-1][0]<p['maximum_target_mps']:
        raise ValueError('Feedforward does not cover the pilot operating range')
    revision=p.get('control_revision',1)
    if not .20<=p.get('minimum_target_mps',.70)<=.70:raise ValueError('Invalid minimum forward target')
    if type(revision) is not int or revision not in (1,2):raise ValueError('Unknown control revision')
    if revision==2:
        from target_speed_control_v2 import validate_profile
        validate_profile(p)
    return dict(p,source_file=str(path.resolve()),source_sha256=hashlib.sha256(raw).hexdigest())


def make_controller(profile,target_mps,started):
    if profile.get('control_revision',1)==2:
        from target_speed_control_v2 import TargetSpeedControllerV2
        return TargetSpeedControllerV2(profile,target_mps,started)
    return TargetSpeedController(profile,target_mps,started)


class TargetSpeedController:
    def __init__(self, profile, target_mps, started):
        if not math.isfinite(target_mps) or not profile.get('minimum_target_mps',.70)<=target_mps<=profile['maximum_target_mps']:
            raise ValueError('Pilot target outside the configured forward range')
        self.p=profile;self.target=target_mps;self.previous=started
        self.reference=0.;self.integral=0.;self.filtered=None;self.sensor_t=None;self.duty=0.

    def feedforward(self, speed):
        points=self.p['feedforward_speed_duty']
        if speed<=0:return 0.
        for (a,u),(b,v) in zip(points,points[1:]):
            if speed<=b:return u+(v-u)*(speed-a)/(b-a)
        raise ValueError('No feedforward extrapolation')

    def step(self, sample, now):
        dt=now-self.previous
        if not math.isfinite(dt) or not 0<=dt<=.12:raise ValueError('Speed control deadline missed')
        if now-sample.t>.12 or sample.t>now+.01:raise ValueError('Fresh OTOS feedback required')
        measured=forward_speed(sample)
        if not math.isfinite(measured):raise ValueError('Finite speed required')
        if self.sensor_t is not None and sample.t<self.sensor_t:raise ValueError('OTOS time regressed')
        fresh=self.sensor_t is None or sample.t>self.sensor_t
        if self.filtered is None:self.filtered=measured
        elif fresh:
            alpha=1-math.exp(-(sample.t-self.sensor_t)/self.p['filter_tau_s'])
            self.filtered+=alpha*(measured-self.filtered)
        if fresh:self.sensor_t=sample.t
        delta=self.target-self.reference
        limit=self.p['acceleration_mps2'] if delta>=0 else self.p['deceleration_mps2']
        self.reference+=max(-limit*dt,min(limit*dt,delta))
        error=self.reference-self.filtered;ff=self.feedforward(self.reference)
        candidate=max(-self.p['integrator_limit'],min(self.p['integrator_limit'],
            self.integral+(self.p['ki']*error*dt if fresh else 0.)))
        correction=max(-self.p['correction_limit'],min(self.p['correction_limit'],self.p['kp']*error+candidate))
        requested=ff+correction
        bounded=max(0.,min(self.p['maximum_duty'],requested))
        # Jump to the measured non-moving PWM region, then slew the output.
        # The velocity reference still starts at zero; actual acceleration is measured.
        base=max(self.duty,self.p['feedforward_speed_duty'][0][1]) if bounded>0 else self.duty
        change=self.p['duty_slew_per_s']*dt
        applied=max(0.,min(self.p['maximum_duty'],max(base-change,min(base+change,bounded))))
        saturated=(error>0 and applied<requested-1e-9) or (error<0 and applied>requested+1e-9)
        if not saturated:self.integral=candidate
        self.duty=applied;self.previous=now
        return dict(target_mps=self.target,ramped_target_mps=self.reference,measured_forward_mps=measured,
            filtered_forward_mps=self.filtered,feedforward_duty=ff,integral_duty=self.integral,
            requested_duty=requested,applied_duty=applied,error_mps=error,saturated=saturated,
            feedback_t=sample.t,feedback_age_s=now-sample.t,fresh_feedback=fresh)
