"""Bounded sensor-only fixed-lag fusion worker, without actuator authority.

Uses the already published OTOS body velocity/gyro and the existing ROS scan
subscription. Optical Motion Tracking is not an input. This is a new live
transfer of the offline prototype, not yet a qualified curve localizer.
"""
from collections import deque
import math
import threading
import time
import numpy as np

LIDAR_COAST_AGE_S = .200
LIDAR_STOP_AGE_S = .300
OBSTACLE_OTOS_MAP_MAX_AGE_S = .500
OBSTACLE_OTOS_MAP_MAX_TRAVEL_M = .40
from continuous_vehicle_motion import continuous_deskew
from lidar_otos_causal_core import robust_fit
from lidar_weighted_fit_v3 import fit as weighted_fit
from lidar_calibration_models_v3 import corrections
from planar_fixed_lag import FixedLag


class ShadowFusion:
    def __init__(self,seed,field_pose,*,initial_pose_source='manual_known_start',calibration=None,profile=None,translation_recovery=False,quality_event=None,timed_translation=False,causal_speed_acceleration_mps2=0.,map_backed_translation=False,output_log_period_s=0.,xy_accel_variance=9.):
        self.bank=FixedLag(seed.t,field_pose,lag=.6,coordinated_turn=True,xy_accel_variance=xy_accel_variance)
        self.lock=threading.Lock();self.queue=deque();self.stop=threading.Event()
        if not math.isfinite(output_log_period_s) or output_log_period_s<0:
            raise ValueError('Invalid fusion log sample period')
        self.output_log_period_s=output_log_period_s
        self.rows=deque(maxlen=None if output_log_period_s else 20000);self.scans=deque(maxlen=4000)
        self.dropped=0;self.error=None;self.latest=None;self.last_source=seed.t
        self.expired_otos = 0
        self.last_expired_otos = None
        self.pending_expired_status = 0
        self.initial_pose_source=initial_pose_source
        self.calibration=calibration
        self.profile=dict(velocity_source='reported',velocity_scale=1.,velocity_angle_deg=0.,
            lever_x_m=0.,lever_y_m=0.,gyro_scale=1.,gyro_bias_dps=0.,
            velocity_sigma_mps=.15,map_xy_sigma_m=.025,map_yaw_sigma_deg=.8,
            increment_period_s=.04,increment_window_s=.04,acceleration_lead_s=0.)
        if set(profile or {})-set(self.profile):raise ValueError('Unknown fusion profile parameter')
        self.profile.update(profile or {})
        if self.profile['velocity_source'] not in ('reported','position_increment'):raise ValueError('Unknown velocity source')
        bounds=dict(velocity_scale=(.94,1.06),velocity_angle_deg=(-4.,4.),lever_x_m=(-.05,.05),
            lever_y_m=(-.05,.05),gyro_scale=(.97,1.03),gyro_bias_dps=(-.5,.5),
            velocity_sigma_mps=(.03,.3),map_xy_sigma_m=(.01,.05),map_yaw_sigma_deg=(.3,2.),
            increment_period_s=(.02,.1),increment_window_s=(.02,.1),acceleration_lead_s=(0.,.02))
        for key,(lo,hi) in bounds.items():
            if not math.isfinite(self.profile[key]) or not lo<=self.profile[key]<=hi:raise ValueError('Invalid fusion profile: '+key)
        self.history=deque();self.last_velocity_t=seed.t;self.last_map=None;self.snapshot=None
        self.processing=deque(maxlen=4000);self.qualification_failures=deque(maxlen=100)
        self.seed_pose=tuple(field_pose);self.seed_time=seed.t
        from curve_translation_quality import TranslationQuality
        if timed_translation and not translation_recovery:raise ValueError('Timed translation requires recovery')
        if map_backed_translation and not (translation_recovery and timed_translation and calibration is not None):
            raise ValueError('Map-backed translation requires timed recovery and frozen map calibration')
        self.translation_quality=TranslationQuality(timing_aware=timed_translation,map_backed=map_backed_translation) if translation_recovery else None
        from curve_map_backed_translation import MapSupport
        self.map_support=MapSupport();self.map_backed_translation=map_backed_translation
        self.localization_mode_events=[];self.last_localization_mode=None
        self.timed_translation=timed_translation
        self.speed_channel=None;self.speed_channel_events=deque(maxlen=20000)
        if causal_speed_acceleration_mps2:
            if not timed_translation:raise ValueError('Causal speed channel requires the explicit timed experiment')
            from curve_causal_speed import CausalSpeedChannel
            self.speed_channel=CausalSpeedChannel(causal_speed_acceleration_mps2)
        self.quality_event=quality_event
        if calibration is not None:
            parameters=calibration['parameters']
            if len(parameters)!=8 or not np.isfinite(parameters).all() or max(abs(v) for v in parameters)>.1:
                raise ValueError('Invalid frozen LiDAR range/angle correction')
        self.thread=threading.Thread(target=self.run,name='SensorOnlyShadowFusion',daemon=True)

    def start(self):self.thread.start()

    def push(self,kind,value):
        with self.lock:
            if len(self.queue)>=256:self.dropped+=1;return
            self.queue.append((kind,value,time.monotonic()))

    def otos(self,sample):self.push('otos',sample)

    def scan(self,message,received_ns,ros_now_ns):
        # Copy only numeric values while ROS owns the message. Map matching and
        # matrix operations stay off the subscription and OTOS threads.
        self.push('scan',dict(received=received_ns/1e9,ros_now=ros_now_ns/1e9,
            stamp=message.header.stamp.sec+message.header.stamp.nanosec/1e9,
            angle_min=float(message.angle_min),angle_increment=float(message.angle_increment),
            time_increment=float(message.time_increment),range_min=float(message.range_min),
            range_max=float(message.range_max),ranges=tuple(message.ranges)))

    def process_otos(self,sample,available):
        if sample.t<=self.last_source:return
        if sample.t < self.bank.seed.t:
            # A newer map factor may already have retired this part of history.
            # Keep the source stale for qualification and carry optical faults forward.
            self.expired_otos += 1
            self.last_expired_otos = dict(source_s=sample.t, oldest_state_s=self.bank.seed.t, available_s=available)
            self.pending_expired_status |= getattr(sample, 'otos_status_raw', 0) & 0xc2
            self.history.clear()
            return False
        if self.pending_expired_status:
            from copy import copy
            sample = copy(sample)
            sample.otos_status_raw = getattr(sample, 'otos_status_raw', 0) | self.pending_expired_status
            self.pending_expired_status = 0
        quality=None
        if self.translation_quality is not None:
            prior=self.bank.at(sample.t);heading=prior.x[2];vx,vy=prior.x[3:5]
            predicted=(math.cos(heading)*vx+math.sin(heading)*vy,-math.sin(heading)*vx+math.cos(heading)*vy)
            count=len(self.translation_quality.events)
            quality=self.translation_quality.update(sample,available,predicted)
            if len(self.translation_quality.events)!=count:
                self.history.clear()
                if self.quality_event:self.quality_event('otos_translation_quality',**quality)
        h=math.radians(sample.h);c,s=math.cos(h),math.sin(h)
        body=np.array((c*sample.vx+s*sample.vy,-s*sample.vx+c*sample.vy))
        correlation=max(1.,.04/(sample.t-self.last_source))
        if self.profile['velocity_source']=='position_increment':
            self.bank.add(sample.t,available,[5],[math.radians(sample.vh*self.profile['gyro_scale']+self.profile['gyro_bias_dps'])],[[.12**2*correlation]])
        self.history.append(sample)
        while len(self.history)>2 and sample.t-self.history[1].t>=self.profile['increment_window_s']:self.history.popleft()
        velocity_t=sample.t;use_velocity=True;velocity_correlation=correlation
        if self.profile['velocity_source']=='position_increment':
            old=self.history[0];dt=sample.t-old.t
            use_velocity=dt>=self.profile['increment_window_s']*.8 and sample.t-self.last_velocity_t>=self.profile['increment_period_s']
            if use_velocity:
                middle=math.radians(old.h)+math.radians((sample.h-old.h+180)%360-180)/2
                cs,sn=math.cos(middle),math.sin(middle)
                dx,dy=(sample.x-old.x)/dt,(sample.y-old.y)/dt
                body=np.array([cs*dx+sn*dy,-sn*dx+cs*dy]);velocity_t=(sample.t+old.t)/2
                velocity_correlation=max(1.,self.profile['increment_window_s']/max(.001,sample.t-self.last_velocity_t))
        if quality is not None and not quality['translation_used']:
            use_velocity=False
        if use_velocity:
            if self.profile['acceleration_lead_s']:
                # One adjusted velocity observation, not a second independent
                # observation of the same OTOS motion. Native acceleration is
                # only a bounded causal 10-ms lead ablation in the study.
                acc=getattr(sample,'acc',None)
                if acc is None or len(acc)!=3 or not np.isfinite(acc).all():raise ValueError('Native acceleration required')
                body+=self.profile['acceleration_lead_s']*np.array([c*acc[0]+s*acc[1],-s*acc[0]+c*acc[1]])
            a=math.radians(self.profile['velocity_angle_deg']);ca,sa=math.cos(a),math.sin(a)
            body=self.profile['velocity_scale']*np.array([ca*body[0]-sa*body[1],sa*body[0]+ca*body[1]])
            body+=math.radians(sample.vh)*np.array([-self.profile['lever_y_m'],self.profile['lever_x_m']])
            variance = self.profile['velocity_sigma_mps']**2*velocity_correlation
            self.bank.add_same_time(velocity_t, available, (
                (dict(body_velocity_axis=0), [body[0]], [[variance]]),
                (dict(body_velocity_axis=1), [body[1]], [[variance]]),
            ))
            self.last_velocity_t=sample.t
        if self.profile['velocity_source']=='reported':
            self.bank.add(sample.t,available,[5],[math.radians(sample.vh*self.profile['gyro_scale']+self.profile['gyro_bias_dps'])],[[.12**2*correlation]])
        self.last_source=sample.t
        self.publish(available)
        if not self.output_log_period_s or not self.rows or self.latest[0]-self.rows[-1][0]>=self.output_log_period_s:
            self.rows.append(self.latest)
        return True

    def publication_pose(self,state,available):
        return state.x, float(np.sqrt(np.linalg.eigvalsh(state.P[:2,:2]).max()))

    def publication_metadata(self, available):
        return {}

    def publish(self,available):
        if available < self.bank.maximum_available - 1e-9:
            raise ValueError('Future arrival')
        state=self.bank.at(available)
        pose, xy_sigma = self.publication_pose(state,available)
        latest=[float(available), *pose.tolist(), float(self.bank.maximum_available)]
        if not np.isfinite(latest).all() or not np.isfinite(state.P).all():
            raise ValueError('Fusion state non-finite')
        navigation_row=latest
        if self.speed_channel:
            navigation_row,diagnostic=self.speed_channel.update(latest)
            self.speed_channel_events.append(diagnostic)
        quality=self.translation_quality.snapshot() if self.translation_quality else None
        support=self.map_support.snapshot()
        mode='otos_gyro_lidar'
        if quality and quality.get('state')=='bridging':mode='gyro_lidar' if self.map_backed_translation else 'gyro_lidar_bridge'
        if mode!=self.last_localization_mode:
            event=dict(t=available,mode=mode,previous_mode=self.last_localization_mode,
                xy_sigma_m=xy_sigma,
                map_source_s=self.last_map,qualified_map_sources=[r['source_s'] for r in support],
                translation_quality=quality)
            self.localization_mode_events.append(event);self.last_localization_mode=mode
            if self.quality_event:self.quality_event('localization_mode',**event)
        metadata=self.publication_metadata(available)
        with self.lock:
            self.latest=latest
            self.snapshot=dict(row=list(latest),last_source=self.last_source,last_map=self.last_map,
                published_s=time.monotonic(),
                navigation_row=list(navigation_row),
                xy_sigma_m=xy_sigma,error=self.error,
                translation_quality=quality,map_support=support,localization_mode=mode,
                **metadata)
        observer = getattr(self, "publish_snapshot", None)
        if observer is not None:
            observer(self.snapshot)

    def navigation_pose(self,now,*,predict=True,blocking=True,allow_otos_travel=False):
        """Only immutable published numeric state is read by the control loop."""
        if not self.lock.acquire(blocking=blocking):return None
        try:
            snapshot=None if self.snapshot is None else dict(self.snapshot)
            error=self.error
        finally:self.lock.release()
        history = getattr(self, "motion_history", None)
        if history is not None:
            snapshot = history.extend(snapshot, now)
        return self.qualified_pose(snapshot, error, now, predict, allow_otos_travel,
                                   self.qualification_failures if blocking else None)

    @staticmethod
    def qualified_pose(snapshot, error, now, predict, allow_otos_travel, failures=None, *, obstacle_bridge=False):
        from types import SimpleNamespace
        def fail(reason):
            def numeric(value):
                try:return float(value) if math.isfinite(float(value)) else None
                except (TypeError,ValueError):return None
            if failures is not None:
                failures.append(dict(t=numeric(now),reason=reason,
                    row_t=None if snapshot is None else numeric(snapshot['row'][0]),
                    source_t=None if snapshot is None else numeric(snapshot['last_source']),
                    map_t=None if snapshot is None else numeric(snapshot['last_map']),
                    xy_sigma_m=None if snapshot is None else numeric(snapshot['xy_sigma_m']),
                    map_unapplied_m=None if snapshot is None else numeric(snapshot.get('map_unapplied_m')),
                    otos_map_travel_m=None if snapshot is None else numeric(snapshot.get('otos_map_travel_m')),
                    allow_otos_travel=allow_otos_travel,
                    motion_propagated=None if snapshot is None else bool(snapshot.get('motion_propagated')),
                    translation_used=None if snapshot is None else (snapshot['translation_quality'] or {}).get('translation_used'),
                    worker_error=error))
            raise ValueError(reason)
        if snapshot is None or error:fail('Fusion worker unavailable')
        try:
            values=[now,*snapshot['row'],snapshot['last_source'],snapshot['xy_sigma_m']]
            if snapshot['last_map'] is not None:values.append(snapshot['last_map'])
            finite=len(snapshot['row'])==8 and all(math.isfinite(float(v)) for v in values)
        except (TypeError,ValueError):finite=False
        if not finite:fail('Fusion state non-finite')
        row=snapshot['row'];age=now-row[0]
        if not -.01<=age<=.12 or now-snapshot['last_source']>.12:fail('Fusion state stale')
        map_deadline = OBSTACLE_OTOS_MAP_MAX_AGE_S if obstacle_bridge else LIDAR_STOP_AGE_S
        if snapshot['last_map'] is None or now-snapshot['last_map']>=map_deadline:fail('Fusion map support stale')
        map_age = max(0., now-snapshot['last_map'])
        travel = snapshot.get('otos_map_travel_m')
        residual = snapshot.get('map_unapplied_m')
        odometry_supported = (allow_otos_travel and travel is not None and math.isfinite(travel)
                              and residual is not None and 0 <= residual <= .035
                              and 0 <= now-snapshot['last_source'] <= .050
                              and (snapshot['translation_quality'] or {}).get('translation_used') is True)
        if map_age >= LIDAR_STOP_AGE_S and (
                not odometry_supported or not snapshot.get("motion_propagated")
                or not 0 <= travel <= OBSTACLE_OTOS_MAP_MAX_TRAVEL_M):
            fail('Obstacle OTOS continuation unqualified')
        if snapshot['xy_sigma_m']>.08 and not odometry_supported:fail('Fusion covariance exceeds pilot bound')
        if snapshot['translation_quality'] is not None:
            from curve_translation_quality import bridge_health
            reason=bridge_health(snapshot['translation_quality'],now,snapshot['last_map'],snapshot['xy_sigma_m'],snapshot['map_support'])
            if reason:fail(reason)
        if snapshot.get("motion_propagated") and map_age >= LIDAR_COAST_AGE_S and not odometry_supported:
            fail("current map support required for motion propagation")
        dt=max(0.,min(.04,age)) if predict else 0.
        x,y,h,vx,vy,w=snapshot.get('navigation_row',row)[1:7]
        return SimpleNamespace(x=x+vx*dt,y=y+vy*dt,h=(h+w*dt+math.pi)%(2*math.pi)-math.pi,
            vx=vx,vy=vy,vh=w,t=row[0],prediction_s=dt,map_age_s=max(0.,now-snapshot['last_map']),
            xy_sigma_m=snapshot['xy_sigma_m'],otos_map_travel_m=travel,map_unapplied_m=residual,
            otos_travel_mode=('obstacle_bridge' if map_age >= LIDAR_STOP_AGE_S
                              else 'slow' if map_age >= LIDAR_COAST_AGE_S else 'relative')
            if odometry_supported and (snapshot['xy_sigma_m']>.08 or map_age >= LIDAR_COAST_AGE_S) else '',
            source_t=snapshot['last_source'],published_s=snapshot.get('published_s',row[0]))

    def control_sample(self,now,*,blocking=True,allow_otos_travel=False):
        """Fresh immutable posterior at its actual timestamp, without extrapolation."""
        pose=self.navigation_pose(now,predict=False,blocking=blocking,allow_otos_travel=allow_otos_travel)
        if pose is None:return None
        pose.h=math.degrees(pose.h)
        pose.vh=math.degrees(pose.vh)
        return pose

    def quality_snapshot(self):
        with self.lock:s=dict(self.snapshot) if self.snapshot else None
        return self.snapshot_quality(s, self.map_backed_translation)

    @staticmethod
    def snapshot_quality(s, map_backed_translation):
        if s is None:return {}
        q=dict(s.get('translation_quality') or {})
        q['localization_mode']=s['localization_mode']
        q['map_support']=s['map_support']
        from curve_translation_quality import bridge_health
        q['map_backed_qualified']=bool(map_backed_translation and q.get('state')=='bridging'
            and bridge_health(q,s['row'][0],s['last_map'],s['xy_sigma_m'],s['map_support']) is None)
        return q

    def speed_channel_snapshot(self):
        with self.lock:return dict(self.speed_channel_events[-1]) if self.speed_channel_events else None

    def process_scan(self,scan,available):
        received=scan['received'];stamp=received+scan['stamp']-scan['ros_now']
        ranges=np.asarray(scan['ranges']);n=len(ranges)
        ids=np.flatnonzero(np.isfinite(ranges)&(ranges>max(.06,scan['range_min']))&(ranges<scan['range_max']))
        tinc=scan['time_increment']
        if (len(ids)<40 or not 0<tinc<.002 or not -.35<=stamp-received<=.02
            or received<self.bank.seed.t):
            self.scans.append(dict(t=received,accepted=False,reason='scan-history-or-clock',
                header_age_s=received-stamp,seed_t=self.bank.seed.t));return
        # Bound the map-matching work in the shared fusion worker. Uniform
        # angular coverage is retained; the original full scan is recorded
        # separately and no navigation freshness threshold is extended.
        valid_count=len(ids)
        if len(ids)>600:ids=ids[np.linspace(0,len(ids)-1,600,dtype=int)]
        # Existing LD06 output reverses acquisition order in the angle array.
        beam_times=stamp+(n-1-ids)*tinc
        if beam_times.max()>available+.08 or beam_times.min()<self.bank.seed.t:
            self.scans.append(dict(t=received,accepted=False,reason='beam-history',
                beam_interval_s=[float(beam_times.min()),float(beam_times.max())],seed_t=self.bank.seed.t,available=available));return
        prior=self.bank.at(received)
        a=scan['angle_min']+ids*scan['angle_increment'];r=ranges[ids]
        if self.calibration is not None:
            dr,da,_,_=corrections('range-spline-angle',self.calibration['parameters'],r,a)
            r=r+dr;a=a+da
        body=np.column_stack((r*np.cos(a)+.0975,r*np.sin(a)))
        points=continuous_deskew(body,beam_times,received,prior.x)
        fitted,quality=(weighted_fit(points,prior.x[:3],'huber6',np.array([.0975,0.]))
            if self.calibration is not None else robust_fit(points,prior.x[:3]))
        if quality['accepted']:
            self.bank.add(received,available,[0,1,2],fitted,np.diag([self.profile['map_xy_sigma_m']**2]*2+[np.radians(self.profile['map_yaw_sigma_deg'])**2]))
            self.last_map=received
            self.map_support.observe(received,available,quality)
        self.scans.append(dict(t=received,available=available,input_valid_points=valid_count,
            fit_point_cap=600,**quality))
        self.publish(available)

    def run(self):
        try:
            while not self.stop.is_set() or self.queue:
                with self.lock:item=self.queue.popleft() if self.queue else None
                if item is None:self.stop.wait(.002);continue
                # Preserve sensor callback availability across a delayed worker.
                # Processor scheduling must not advance the lag window past
                # measurements that are still queued. Output age remains real
                # and is independently checked before navigation may use it.
                available=max(item[2],self.bank.maximum_available)
                started=time.monotonic()
                if item[0]=='otos':self.process_otos(item[1],available)
                else:self.process_scan(item[1],available)
                finished=time.monotonic()
                if item[0]=='scan' or finished-started>.02:
                    self.processing.append(dict(kind=item[0],enqueued_s=item[2],started_s=started,
                        completed_s=finished,queue_wait_s=started-item[2],duration_s=finished-started))
        except Exception as exc:self.error=f'{type(exc).__name__}: {exc}'

    def close(self):
        self.stop.set();self.thread.join(3.)
        return dict(enabled=True,actuator_authority=False,
            optical_reference_input=self.initial_pose_source.startswith('optical_'),
            initial_pose_source=self.initial_pose_source,dynamic_optical_reference_input=False,
            frozen_lidar_calibration=self.calibration,
            fusion_profile=self.profile,seed_time_s=self.seed_time,seed_pose_m_rad=self.seed_pose,
            input_queue_dropped=self.dropped,error=self.error,worker_alive=self.thread.is_alive(),
            otos_outputs=list(self.rows),otos_output_log_period_s=self.output_log_period_s,scan_results=list(self.scans),
            translation_recovery_enabled=self.translation_quality is not None,
            timed_translation_enabled=self.timed_translation,
            map_backed_translation_enabled=self.map_backed_translation,
            translation_clean_recovery_s=self.translation_quality.clean_recovery_s if self.translation_quality else None,
            localization_mode_events=list(self.localization_mode_events),
            translation_quality_events=list(self.translation_quality.events) if self.translation_quality else [],
            causal_speed_channel_events=list(self.speed_channel_events),
            causal_speed_acceleration_mps2=self.speed_channel.limit if self.speed_channel else 0.,
            dropped_late=self.bank.dropped_late,rewinds=self.bank.rewinds,
            expired_otos=self.expired_otos,last_expired_otos=self.last_expired_otos,
            processing_timings=list(self.processing),qualification_failures=list(self.qualification_failures),
            scan_fit_point_cap=600,
            qualification='New live shadow transfer; no dynamic curve validation or control authority.')
