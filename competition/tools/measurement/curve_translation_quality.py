"""Causal OTOS translation quarantine; gyro and LiDAR stay independent inputs.

Legacy direction rules are ported from SharedState.evaluate_otos_pose_jump.
Thresholds are engineering pilot bounds, not sensor fault probabilities.
"""
from collections import deque
import math


def angle(a, b, minimum=.001):
    na=math.hypot(*a);nb=math.hypot(*b)
    if min(na,nb)<minimum:return None
    return math.degrees(math.acos(max(-1.,min(1.,sum(x*y for x,y in zip(a,b))/(na*nb)))))


def legacy_rules(previous, sample, history):
    dt=sample.t-previous.t
    if not .004<=dt<=.12:return []
    delta=(sample.x-previous.x,sample.y-previous.y);dist=math.hypot(*delta)
    implied=tuple(v/dt for v in delta);reported=(sample.vx,sample.vy)
    mismatch=math.hypot(*(x-y for x,y in zip(implied,reported)))
    av=angle(implied,reported,.15);recent=list(history)[-5:]
    trend=(previous.x-recent[0].x,previous.y-recent[0].y) if len(recent)>=5 else (0.,0.)
    at=angle(delta,trend) if len(recent)>=5 else None
    rules=[]
    if dist>=.020 and av is not None and av>=110 and mismatch>=.75:rules.append('velocity_contradiction')
    if dist>=.025 and math.hypot(*trend)>=.050 and at is not None and at>=135 and mismatch>=.55:rules.append('trend_reversal')
    if dist>=.035 and math.hypot(*implied)>=1.45 and mismatch>=.90 and ((av is not None and av>=70) or (at is not None and at>=90)):rules.append('fast_suspicious')
    return rules


class TranslationQuality:
    def __init__(self,*,timing_aware=False,map_backed=False):
        if map_backed and not timing_aware:raise ValueError('Map-backed translation requires timing-aware recovery')
        self.previous=None;self.history=deque(maxlen=60);self.legacy_history=deque(maxlen=8)
        self.state='healthy';self.since=None;self.clean_since=None;self.events=[]
        self.last_t=None;self.gyro_integral=0.;self.previous_yaw_rate=None
        self.timing_aware=timing_aware
        self.map_backed=map_backed
        self.maximum_bridge_s=None if map_backed else .80 if timing_aware else .40
        self.clean_recovery_s=.30 if map_backed else .12

    def update(self,sample,available,predicted_body_velocity=None):
        if self.last_t is not None and sample.t<=self.last_t:return self.snapshot()
        reasons=[];previous=self.previous;consistency=None
        status=getattr(sample,'otos_status_raw',0)
        status_time=getattr(sample,'otos_status_read_s',None)
        if status&2:reasons.append('optical_tracking_warning')
        if status&64:reasons.append('optical_sensor_error')
        if previous is not None:
            reasons+=legacy_rules(previous,sample,self.legacy_history)
            dt=sample.t-previous.t
            from curve_translation_timing import increment_consistency
            consistency=increment_consistency(previous,sample,self.timing_aware)
            # Source-local check does not depend on a filter's position or map.
            if consistency['residual_m']>max(.012,.6*dt):
                reasons.append('increment_velocity_disagreement')
        self.history.append(sample)
        while len(self.history)>2 and sample.t-self.history[1].t>=.20:self.history.popleft()
        # The rolling guard is retained as a secondary detector while healthy;
        # its old faulty samples cannot repeatedly relatch recovery.
        if self.state=='healthy' and len(self.history)>1 and sample.t-self.history[0].t>=.15:
            rows=list(self.history);ix=iy=0.
            for a,b in zip(rows,rows[1:]):
                dt=b.t-a.t;ix+=(a.vx+b.vx)*dt/2;iy+=(a.vy+b.vy)*dt/2
            if math.hypot(sample.x-rows[0].x-ix,sample.y-rows[0].y-iy)>.06:
                reasons.append('position_velocity_window')
        # A frozen position AND reported velocity need an external motion
        # prediction. Use only the released fusion state, never optical truth.
        if predicted_body_velocity is not None and len(self.history)>1:
            rows=list(self.history);old=next((r for r in reversed(rows) if sample.t-r.t>=.035),None)
            if old is not None:
                dt=sample.t-old.t;h=math.radians((old.h+((sample.h-old.h+180)%360-180)/2))
                dx,dy=(sample.x-old.x)/dt,(sample.y-old.y)/dt
                measured=(math.cos(h)*dx+math.sin(h)*dy,-math.sin(h)*dx+math.cos(h)*dy)
                if math.hypot(*(a-b for a,b in zip(measured,predicted_body_velocity)))>.60:
                    reasons.append('released_fusion_motion_disagreement')
        before=self.state
        if reasons:
            if self.state=='healthy':self.state='bridging';self.since=available
            self.clean_since=None;self.history.clear();self.history.append(sample)
        elif self.state=='bridging':
            if self.clean_since is None:self.clean_since=sample.t
            if sample.t-self.clean_since>=self.clean_recovery_s:
                self.state='healthy';self.since=None;self.history.clear();self.history.append(sample)
        self.previous=sample;self.last_t=sample.t;self.legacy_history.append(sample)
        row=dict(sample_t=sample.t,available=available,state=self.state,previous_state=before,
            reasons=reasons,translation_used=self.state=='healthy',bridge_started=self.since,
            gyro_retained=True,maximum_bridge_s=self.maximum_bridge_s,
            map_backed_translation=self.map_backed,clean_recovery_s=self.clean_recovery_s,
            clean_elapsed_s=0. if self.clean_since is None else max(0.,sample.t-self.clean_since),
            otos_status_raw=status,otos_status_read_s=status_time,
            timed_map_bridge=self.timing_aware,increment_consistency=consistency)
        if before!=self.state:
            self.events.append(row)
        self.current=row
        return self.snapshot()

    def snapshot(self):
        return dict(getattr(self,'current',dict(state=self.state,translation_used=self.state=='healthy',bridge_started=self.since)))


def bridge_health(quality,now,last_map,xy_sigma_m=None,map_support=None):
    if quality.get('state')!='bridging':return None
    if quality.get('map_backed_translation'):
        from curve_map_backed_translation import map_backed_health
        return map_backed_health(now,last_map,xy_sigma_m,map_support or [])
    age=now-quality['bridge_started']
    if age>.40:
        if not quality.get('timed_map_bridge') or age>.80:return 'otos_translation_bridge_expired'
        if last_map is None or not 0<=now-last_map<=.12:return 'otos_translation_bridge_map_stale'
        # The published fusion already has an independent 80-mm covariance
        # bound. Do not impose a second 50-mm boundary at exactly 400 ms while
        # the same fresh map-supported state remains generally qualified.
        if xy_sigma_m is None or not math.isfinite(xy_sigma_m) or not 0<=xy_sigma_m<=.08:
            return 'otos_translation_bridge_covariance'
    if last_map is None or now-last_map>.20:return 'otos_translation_bridge_map_stale'
    return None


class FusedVelocityObserver:
    def update(self,sample):
        h=math.radians(sample.h)
        return sample.vx*math.cos(h)+sample.vy*math.sin(h)


def fusion_speed_controller(profile,target,started):
    from target_speed_control_v2 import TargetSpeedControllerV2
    controller=TargetSpeedControllerV2(profile,target,started)
    # The model's velocity is already consistent with its own state. Do not
    # treat map-corrected positions as a second raw OTOS velocity observation.
    controller.observer=FusedVelocityObserver()
    return controller
