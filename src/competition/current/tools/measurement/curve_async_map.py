"""Prepared process-isolated map fitting; not selected by current live pilots.

The child receives numeric scans and priors only. It never opens sensors,
actuators, files or a network connection. One fit may be in flight; busy map
scans are explicitly skipped while the full native recorder remains independent.
"""
import json
import math
import multiprocessing as mp
import os
import threading
from functools import partial
from pathlib import Path
from queue import Empty,Full
import time
import numpy as np
from curve_shadow import ShadowFusion
from continuous_vehicle_motion import continuous_deskew
from lidar_calibration_models_v3 import corrections
from lidar_otos_causal_core import robust_fit
from lidar_weighted_fit_v3 import fit as weighted_fit
from process_parent_lifetime import owned_child


def solve_scan(packet, *, near_range_raw=False, near_wall_normal=False, fit_mode='huber6'):
    scan=packet['scan'];prior=np.asarray(packet['prior']);ranges=np.asarray(scan['ranges'])
    n=len(ranges);ids=np.flatnonzero(np.isfinite(ranges)&(ranges>max(.06,scan['range_min']))&(ranges<scan['range_max']))
    count=len(ids)
    normal_observations={}
    if near_wall_normal:
        near_ids=ids[ranges[ids]<=.25]
        if len(near_ids)>=24:
            from lidar_near_wall_fit import observe
            angles=scan['angle_min']+near_ids*scan['angle_increment']
            radii=ranges[near_ids]
            times=packet['stamp']+(n-1-near_ids)*scan['time_increment']
            raw=np.column_stack((radii*np.cos(angles)+.0975,radii*np.sin(angles)))
            normal_observations=observe(continuous_deskew(raw,times,scan['received'],prior),prior[:3])
    if count>600:ids=ids[np.linspace(0,count-1,600,dtype=int)]
    a=scan['angle_min']+ids*scan['angle_increment'];r=ranges[ids]
    beam=packet['stamp']+(n-1-ids)*scan['time_increment']
    near=r<=.25
    if packet['calibration'] is not None:
        dr,da,_,_=corrections('range-spline-angle',packet['calibration']['parameters'],r,a)
        if near_range_raw:
            # Evaluate the uncorrected near-range band without a discontinuity
            # in the transition to the next calibrated range knot.
            weight=np.clip((r-.20)/.20,0.,1.)
            dr=dr*weight*weight*(3.-2.*weight)
        r=r+dr;a=a+da
    body=np.column_stack((r*np.cos(a)+.0975,r*np.sin(a)))
    points=continuous_deskew(body,beam,scan['received'],prior)
    if normal_observations:
        # Use the short returns once, for the direction the wall observes.
        points=points[~near]
    pose,quality=(weighted_fit(points,prior[:3],fit_mode,np.array([.0975,0.]))
        if packet['calibration'] is not None else robust_fit(points,prior[:3]))
    return dict(received=scan['received'],pose=pose.tolist(),quality=quality,
        input_valid_points=count,fit_point_cap=600,normal_observations=normal_observations)


def record_timing_identity(role):
    directory = os.environ.get("CARLTRON_TIMING_DIR")
    enforced = bool(os.environ.get("CARLTRON_LOCALIZATION_CGROUP"))
    identity = dict(pid=os.getpid(), tid=threading.get_native_id())
    if enforced:
        from robot_core.localization_schedule import placement
        identity.update(placement())
        if not directory:
            raise RuntimeError("Missing timing directory for the localization placement check")
    if directory:
        path = Path(directory) / f"{role}.json"
        temporary = path.with_suffix(".partial")
        try:
            temporary.write_text(json.dumps(identity), encoding="utf-8")
            temporary.replace(path)
        except OSError:
            if enforced:
                raise


def _child(inbox,outbox,solver=solve_scan,*,pipe_results=False):
    record_timing_identity("map-fit")
    write = outbox.send if pipe_results else outbox.put
    rejection_trace = os.environ.get("CARLTRON_MAP_REJECTION_TRACE")
    rejections = []
    # Module imports complete before signalling readiness.
    write(dict(ready=True))
    try:
        while True:
            packet=inbox.get()
            if packet is None:return
            wall=time.monotonic();cpu=time.process_time()
            try:result=solver(packet)
            except Exception as exc:result=dict(error=f'{type(exc).__name__}: {exc}')
            complete=time.monotonic()
            result.update(fit_started_s=wall,fit_completed_s=complete,
                fit_wall_s=complete-wall,fit_cpu_s=time.process_time()-cpu)
            write(result)
            if (rejection_trace and len(rejections) < 8 and
                    result.get('quality', {}).get('reason') == 'motion-fit-quality-or-step'):
                # Keep the already-owned request in memory. Format and write it only at shutdown.
                rejections.append(dict(packet=packet, fit=result))
    except (EOFError,BrokenPipeError):pass
    finally:
        inbox.close()
        outbox.close()
        if rejection_trace:
            Path(rejection_trace).write_text(json.dumps(rejections, default=lambda value: value.tolist()), encoding='utf-8')


class MapWorker:
    def __init__(self,*,solver=solve_scan,fast_results=False):
        self.context=mp.get_context('spawn');self.inbox=None;self.outbox=None;self.process=None;self.pending=False;self.closed=False
        self.solver=solver
        self.fast_results=fast_results

    @property
    def ready_handle(self):
        return self.outbox if self.fast_results and self.pending else None

    def receive_result(self, timeout=0):
        if self.fast_results:
            try:
                if not self.outbox.poll(timeout):
                    raise Empty
                return self.outbox.recv()
            except BrokenPipeError as exc:
                raise EOFError("Map result pipe closed") from exc
        return self.outbox.get(timeout=timeout) if timeout else self.outbox.get_nowait()

    def start(self):
        if self.closed:raise RuntimeError('Closed numeric worker cannot be restarted')
        if self.process is not None:
            if self.process.is_alive():return
            raise RuntimeError('Closed numeric worker cannot be restarted')
        self.inbox=self.context.Queue(maxsize=1)
        if self.fast_results:
            self.outbox, writer = self.context.Pipe(duplex=False)
        else:
            self.outbox = writer = self.context.Queue(maxsize=1)
        target = partial(_child, solver=self.solver, pipe_results=self.fast_results)
        self.process=self.context.Process(target=owned_child,args=(os.getpid(),target,self.inbox,writer),name='NumericMapFit',daemon=True)
        self.process.start()
        if self.fast_results:
            writer.close()
        try:ready=self.receive_result(timeout=10.)
        except (Empty, EOFError):ready=None
        if ready!=dict(ready=True):self.close();raise RuntimeError('Numeric map worker failed to initialize')

    def submit(self,packet):
        if self.pending:return False
        if self.process is None or not self.process.is_alive():raise RuntimeError('Numeric map worker unavailable')
        # Queue serialization/pipe transfer belongs to its feeder thread. The
        # fusion loop must never wait for the numeric child to read a packet.
        try:self.inbox.put_nowait(packet)
        except Full:return False
        self.pending=True;return True

    def poll(self):
        if not self.pending:return None
        try:result=self.receive_result()
        except EOFError as exc:
            raise RuntimeError('Numeric map worker closed its result channel with a pending fit') from exc
        except Empty:
            if not self.process.is_alive():raise RuntimeError('Numeric map worker exited with pending fit')
            return None
        self.pending=False
        if result.get('error'):raise RuntimeError('Numeric map fit failed: '+result['error'])
        return result

    def close(self):
        if self.closed:return
        self.closed=True
        if self.process is not None:
            if self.process.is_alive():
                if self.pending:
                    try:self.receive_result(timeout=1.);self.pending=False
                    except (Empty, EOFError):pass
                if not self.pending:
                    try:self.inbox.put_nowait(None)
                    except (Full,OSError,EOFError):pass
                self.process.join(1.)
                if self.process.is_alive():self.process.terminate();self.process.join(1.)
            self.inbox.cancel_join_thread()
            self.inbox.close()
            if not self.fast_results:
                self.outbox.cancel_join_thread()
            self.outbox.close()


class AsyncMapFusion(ShadowFusion):
    def __init__(self,*args,worker_factory=MapWorker,**kwargs):
        super().__init__(*args,**kwargs);self.map_worker=worker_factory();self.map_busy_skips=0
        self.map_xy_limit_m=None
        self.stationary_input_max_age_s=None
        self.stationary_stale_inputs={'otos':0,'scan':0}
        self.stationary_pending_status=0
        self.defer_busy_scans = False
        self.deferred_scan = None
        self.otos_timing = None
        self.map_submit_times = {}

    def submit_scan(self, scan, stamp):
        packet = self.map_packet(scan, stamp)
        submitted = time.monotonic()
        if not self.map_worker.submit(packet):
            return False
        self.map_submit_times[scan["received"]] = submitted
        return True

    def stationary_input(self,item,now):
        """Drain expired work before arm while preserving native capture and fault bits."""
        kind,value,enqueued=item
        limit=self.stationary_input_max_age_s
        if limit is not None and now-enqueued>limit:
            self.stationary_stale_inputs[kind]+=1
            if kind=='otos':
                self.stationary_pending_status |= getattr(value,'otos_status_raw',0)
            return None
        if kind=='otos' and self.stationary_pending_status:
            from copy import copy
            value=copy(value)
            value.otos_status_raw=getattr(value,'otos_status_raw',0)|self.stationary_pending_status
            self.stationary_pending_status=0
        return kind,value,enqueued

    def start(self):
        self.map_worker.start()
        try:super().start()
        except BaseException:self.map_worker.close();raise

    def process_scan(self,scan,available):
        received=scan['received'];stamp=received+scan['stamp']-scan['ros_now']
        r=np.asarray(scan['ranges']);ids=np.flatnonzero(np.isfinite(r)&(r>max(.06,scan['range_min']))&(r<scan['range_max']))
        if (len(ids)<40 or not 0<scan['time_increment']<.002 or not -.35<=stamp-received<=.02 or received<self.bank.seed.t):
            self.scans.append(dict(t=received,accepted=False,reason='scan-history-or-clock'));return
        beam=stamp+(len(r)-1-ids)*scan['time_increment']
        if beam.max()>available+.08 or beam.min()<self.bank.seed.t:
            self.scans.append(dict(t=received,accepted=False,reason='beam-history'));return
        if self.defer_busy_scans and self.map_worker.pending:
            if self.deferred_scan is not None:
                self.scans.append(dict(t=self.deferred_scan[0]['received'], accepted=False,
                                       reason='map-queued-superseded'))
            self.deferred_scan = (scan, stamp)
            return
        if not self.submit_scan(scan, stamp):
            self.map_busy_skips+=1;self.scans.append(dict(t=received,accepted=False,reason='map-fit-busy'))

    def map_packet(self,scan,stamp):
        return dict(scan=scan,stamp=stamp,prior=self.bank.at(scan['received']).x.tolist(),calibration=self.calibration)

    def accept_result(self,result,available):
        received=result['received'];quality=dict(result['quality'])
        measurement_t=result.get('measurement_t',received)
        pose=result.get('pose')
        if (not isinstance(pose,(list,tuple)) or len(pose)!=3
            or not all(math.isfinite(float(v)) for v in [received,measurement_t,available,*pose])):
            raise ValueError('Non-finite or malformed map result')
        if measurement_t>received+1e-9 or received>available+1e-9:
            raise ValueError('Future map result received before availability')
        if type(quality.get('accepted')) is not bool:raise ValueError('Malformed map acceptance flag')
        # Old work never masquerades as a fresh map observation. Actual result
        # release time is passed to the lag bank; source time stays unchanged.
        if measurement_t<self.bank.seed.t:
            quality.update(accepted=False,reason='map-result-outside-lag')
        else:
            normal=result.get('normal_observations',{})
            axes=result.get('measurement_axes',(0,1,2)) if quality['accepted'] else sorted(normal)
            if axes:
                values=list(pose)
                variances=list(result.get('pose_variances', [self.profile['map_xy_sigma_m']**2]*2+
                                          [math.radians(self.profile['map_yaw_sigma_deg'])**2]))
                for axis,observation in normal.items():
                    values[axis]=observation['position_m']
                    variances[axis]=(.006+observation['spread_m'])**2
                cap=self.map_xy_limit_m
                if cap is not None and self.translation_quality is not None:
                    if not self.translation_quality.snapshot()['translation_used']:
                        cap=None
                xy_axes=[axis for axis in axes if axis in (0,1)] if cap is not None else []
                if xy_axes:
                    prior=self.bank.at(measurement_t).x
                    size=math.sqrt(sum((values[axis]-prior[axis])**2 for axis in xy_axes))
                    if size>cap:
                        scale=cap/size
                        for axis in xy_axes:
                            values[axis]=prior[axis]+scale*(values[axis]-prior[axis])
                        quality.update(xy_innovation_before_cap_m=size,xy_innovation_cap_m=cap)
                self.bank.add(measurement_t,available,axes,[values[i] for i in axes],np.diag([variances[i] for i in axes]))
                quality.update(fused_measurement_axes=list(axes),fused_measurement=[float(values[i]) for i in axes])
            if normal:quality['near_wall_normals']=normal
            if quality['accepted']:
                source_t = result.get('support_time', received)
                self.last_map=source_t
                self.map_support.observe(source_t,available,quality)
        self.scans.append(dict(t=received,available=available,input_valid_points=result['input_valid_points'],
            fit_point_cap=600,fit_wall_s=result.get('fit_wall_s'),fit_cpu_s=result.get('fit_cpu_s'),
            map_fit_pose_m_rad=[float(v) for v in pose],**quality))
        if measurement_t!=received:
            self.scans[-1]['measurement_t']=measurement_t
        self.publish(available)
        self.scans[-1]['published_pose']=self.latest[:7]

    def run(self):
        if os.environ.get("CARLTRON_TIMING_DIR"):
            from collections import deque
            self.otos_timing = deque(maxlen=30000)
        record_timing_identity("filter")
        try:
            while not self.stop.is_set() or self.queue:
                result=self.map_worker.poll()
                if result is not None:
                    started=time.monotonic();wall=time.perf_counter();cpu=time.thread_time()
                    self.accept_result(result,max(started,self.bank.maximum_available))
                    completed=time.monotonic()
                    scan=self.scans[-1]
                    self.processing.append(dict(kind='map-result',started_s=started,completed_s=completed,
                        duration_s=time.perf_counter()-wall,cpu_s=time.thread_time()-cpu,received_s=scan['t'],
                        fit_submitted_s=self.map_submit_times.pop(scan['t'], None),
                        fit_started_s=result.get('fit_started_s'),fit_completed_s=result.get('fit_completed_s'),
                        measurement_s=scan.get('measurement_t',scan['t']),accepted=scan['accepted']))
                    if self.deferred_scan is not None:
                        deferred, stamp = self.deferred_scan
                        self.deferred_scan = None
                        # Form the prior only when the previous fit has been applied.
                        if completed - deferred['received'] > .100:
                            self.scans.append(dict(t=deferred['received'], accepted=False, reason='map-queued-stale'))
                        elif not self.submit_scan(deferred, stamp):
                            self.scans.append(dict(t=deferred['received'], accepted=False, reason='map-queued-unavailable'))
                receive = getattr(self, "receive_input", None)
                if receive is None:
                    with self.lock:item=self.queue.popleft() if self.queue else None
                    if item is None:self.stop.wait(.002);continue
                else:
                    item = receive()
                    if item is None:continue
                if self.stationary_input_max_age_s is not None or self.stationary_pending_status:
                    item=self.stationary_input(item,time.monotonic())
                    if item is None:continue
                # A rejected map fit can publish without advancing the bank.
                # Queued OTOS work must still follow that published timestamp.
                published=self.latest[0] if self.latest is not None else self.bank.maximum_available
                available=max(item[2],self.bank.maximum_available,published)
                started=time.monotonic();cpu=time.thread_time()
                if item[0]=='otos':self.process_otos(item[1],available)
                else:self.process_scan(item[1],available)
                finished=time.monotonic()
                if item[0] == 'otos' and self.otos_timing is not None:
                    self.otos_timing.append((item[1].t, item[2], started, finished, time.thread_time()-cpu))
                if item[0]=='scan' or finished-started>.02:
                    self.processing.append(dict(kind=item[0],enqueued_s=item[2],started_s=started,
                        completed_s=finished,queue_wait_s=started-item[2],duration_s=finished-started,cpu_s=time.thread_time()-cpu))
        except Exception as exc:
            import traceback
            self.error = f'{type(exc).__name__}: {exc}'
            self.failure_traceback = traceback.format_exc()

    def close(self):
        try:result=super().close()
        finally:self.map_worker.close()
        result.update(map_fitting_backend='separate_numeric_process',map_busy_skipped_scans=self.map_busy_skips)
        if self.deferred_scan is not None:
            result['scan_results'].append(dict(t=self.deferred_scan[0]['received'], accepted=False,
                                               reason='map-queued-shutdown'))
        if any(self.stationary_stale_inputs.values()):
            result['stationary_stale_inputs']=self.stationary_stale_inputs
        if self.otos_timing is not None:
            result['otos_timing'] = dict(columns=('source_s', 'enqueued_s', 'started_s', 'completed_s', 'cpu_s'),
                                        rows=list(self.otos_timing))
        if self.error:
            result['failure_traceback'] = getattr(self, 'failure_traceback', None)
        return result
