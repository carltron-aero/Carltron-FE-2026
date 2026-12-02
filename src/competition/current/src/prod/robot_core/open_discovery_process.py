"""Bounded, hardware-free processing of accepted native LiDAR sweeps."""

from collections import deque
import math
import multiprocessing as mp
import os
import queue
import time

import numpy as np

from . import open_layout as layout
from .open_discovery import FaceBounds, MarginReplay, replay_scan, stationary_face_votes


def refine_start(scans, pose, calibration, *, recovery_sweep_period=None):
    """Bounded stationary fit used before arming the native discovery route."""
    from curve_map_backed_translation import qualified_map_fit
    from lidar_wall_consensus import fit_absolute_wall_pose

    prior = np.asarray((pose.x+1.5, pose.y+1.5, math.radians(pose.h)))
    fits = []
    for xy in scans[-3:]:
        if recovery_sweep_period is not None:
            radius = np.linalg.norm(xy, axis=1)
            xy = xy[(radius >= .06) & (radius < 4.25)]
        take = np.linspace(0, len(xy)-1, min(len(xy), 420), dtype=int)
        x, y = xy[take].T
        polar = np.column_stack((np.arctan2(y, x), np.hypot(x, y), np.zeros(len(x))))
        estimate, quality = fit_absolute_wall_pose(polar, prior, calibration)
        if recovery_sweep_period is not None and not quality.get('accepted'):
            from curve_wall_aware_shadow import stationary_wall_support

            # Recovery is physically stationary. Approximate each reverse-
            # ordered beam's midpoint offset from the measured sweep cadence.
            dt = -polar[:, 0]*recovery_sweep_period/math.tau
            estimate, quality = stationary_wall_support(polar, prior, calibration, estimate, quality, dt)
        offset = estimate-prior
        offset[2] = math.remainder(offset[2], math.tau)
        if (qualified_map_fit(quality) and quality['walls'] >= 3
                and np.linalg.norm(offset[:2]) < .06 and abs(offset[2]) < math.radians(4.)):
            fits.append(offset)
    if len(fits) < 2 or max(np.ptp(fits, axis=0)[:2]) > .014 or np.ptp(fits, axis=0)[2] > math.radians(.8):
        return None
    x, y, heading = prior+np.median(fits, axis=0)
    return float(x-1.5), float(y-1.5), math.degrees(heading), len(fits)


def native_schedule(snapshot, now):
    """Hold the planned route through recoverable detector delays."""
    result = dict(snapshot or {}, measured_turn_schedule=True, retain_driven_route=True)
    if now - result.get('source_t', result.get('published_t', -math.inf)) > .25:
        # Stale clearance cannot arm a new inside turn. Keep prior positive
        # wall evidence and any veto until a fresh result is available.
        result['sections'] = {side: item for side, item in result.get('sections', {}).items()
                              if item['vote'] == 1 or item['caution']}
        result['stale'] = True
    return result


class NativeLayout:
    def __init__(self):
        self.bounds = FaceBounds()
        self.policy = MarginReplay(True, record_trace=False)
        self.profiles = {'running': self.policy}

    def update(self, source, available, origins, rays, ranges):
        if not self.policy.last_source < source <= available <= source+.25:
            return False
        replay_scan(source, available, origins, rays, ranges, self.profiles, self.bounds)
        return True

    def seed(self, samples, pose, calibration, *, replay_batch_age=False):
        from lidar_calibration_models_v3 import corrections
        from lidar_wall_template import SENSOR_X

        stationary = layout.LayoutEvidence()
        if not samples:
            return
        theta = math.radians(pose.h)
        sensor = (pose.x+1.5+SENSOR_X*math.cos(theta), pose.y+1.5+SENSOR_X*math.sin(theta))
        newest = samples[-1][0]
        for source, packet in samples:
            if newest - source > .35:
                continue
            # Startup supplies a batch qualified at one stationary pose.
            # Build its evidence in capture order. Moving sweeps still use
            # the age between their source and available timestamps.
            available = newest if replay_batch_age else source
            xy = np.frombuffer(packet, dtype=np.float64).reshape(-1, 2)
            angle = np.arctan2(xy[:, 1], xy[:, 0])
            ranges = np.hypot(xy[:, 0], xy[:, 1])
            dr, da, _, _ = corrections('range-spline-angle', calibration, ranges, angle)
            angle += da+theta
            rays = np.column_stack((np.cos(angle), np.sin(angle)))
            origins = np.broadcast_to(sensor, rays.shape)
            if not self.update(source, available, origins, rays, ranges+dr):
                continue
            stationary.update(source, available, stationary_face_votes(origins, rays, ranges+dr))
            for side, profile in zip(layout.SECTIONS, self.policy.sides, strict=True):
                evidence = profile.evidence
                vote = stationary.published.get(side, {}).get('vote', 0)
                if vote and not evidence.classification and not evidence.caution:
                    evidence.classification = vote

    def snapshot(self):
        sections = {}
        for side, profile in zip(layout.SECTIONS, self.policy.sides, strict=True):
            evidence = profile.evidence
            sections[side] = dict(vote=int(evidence.classification), caution=bool(evidence.caution),
                                  classification={1: 'close', -1: 'far', 0: 'unknown'}[evidence.classification])
        return sections


def project_scan(packet, calibration):
    from continuous_vehicle_motion import constant_twist_motion
    from lidar_calibration_models_v3 import corrections
    from lidar_otos_causal_core import rotate
    from lidar_wall_template import SENSOR_X

    source, _, stamp, ranges, angle_min, angle_inc, beam_dt, range_min, range_max, prior, fit, extra = packet
    ranges = np.frombuffer(ranges, dtype=np.float32).astype(np.float64)
    index = np.flatnonzero(np.isfinite(ranges) & (ranges >= max(.06, range_min)) & (ranges <= min(4.5, range_max)))
    angle, selected = angle_min+index*angle_inc, ranges[index]
    if len(index) < 40:
        return None
    dt = stamp+(len(ranges)-1-index)*beam_dt-source
    dr, da, _, _ = corrections('range-spline-angle', calibration, selected, angle)
    translation, heading = constant_twist_motion(dt, np.r_[rotate(prior[:2], -prior[3]), prior[2]])
    origins = np.asarray(fit[:2])+rotate(translation+rotate([SENSOR_X, 0.], heading), fit[2])
    origins += dt[:, None]*np.asarray(extra)
    bearing = angle+da+heading+fit[2]
    return origins, np.column_stack((np.cos(bearing), np.sin(bearing))), selected+dr


def _run(inbox, outbox, stopped, booted, startup):
    if os.name == 'posix':
        os.nice(5)
    booted.set()
    while not stopped.is_set():
        try:
            calibration, startup_pose, stationary = startup.get(timeout=.025)
            break
        except queue.Empty:
            continue
    else:
        return
    discovery = NativeLayout()
    discovery.seed(stationary, startup_pose, calibration)
    seed_sections = discovery.snapshot()
    qualified = {section: {} for section in seed_sections}
    outbox.put(dict(ready=True, sections=seed_sections, published_t=time.monotonic(), stationary=seed_sections,
                    first_moving_qualification_s=qualified))
    began, cpu_start = time.monotonic(), time.process_time()
    sequence, handled, missed, expired = 0, 0, 0, 0
    delays = deque(maxlen=512)
    cpu = 0.
    while not stopped.is_set():
        next_sequence, packet = inbox.take(sequence)
        if packet is None:
            time.sleep(.002)
            continue
        missed += next_sequence-sequence-1
        sequence = next_sequence
        source, accepted = packet[:2]
        if not source <= accepted <= time.monotonic() <= source+.25:
            expired += 1
            continue
        begin = time.process_time()
        geometry = project_scan(packet, calibration)
        published = time.monotonic()
        if geometry is None or not discovery.update(source, published, *geometry):
            continue
        published = time.monotonic()
        cpu += time.process_time()-begin
        delays.append((published-accepted)*1000.)
        handled += 1
        delay_p95 = float(np.percentile(delays, 95))
        sections = discovery.snapshot()
        newly_qualified = []
        for section, evidence in sections.items():
            classification = evidence['classification']
            if classification in ('far', 'close') and not evidence['caution'] and classification not in qualified[section]:
                qualified[section][classification] = published
                newly_qualified.append((section, classification))
        if not outbox.put(dict(ready=True, sections=sections, published_t=published, source_t=source,
                               stationary=seed_sections, analyzed=handled, superseded=missed, expired=expired,
                               first_moving_qualification_s=qualified,
                               fit_to_decision_p95_ms=delay_p95, geometry_cpu_s=cpu,
                               total_cpu_s=time.process_time()-cpu_start, elapsed_s=published-began)):
            for section, classification in newly_qualified:
                del qualified[section][classification]


class NativeOpenWorker:
    def __init__(self, calibration=None, startup_pose=None, stationary=()):
        from .motion_process import LatestPacket
        from process_parent_lifetime import owned_child

        ctx = mp.get_context('spawn')
        self.input = LatestPacket(ctx, 65536, staged=True)
        self.output = LatestPacket(ctx, 8192, staged=True)
        self.stop = ctx.Event()
        self.booted = ctx.Event()
        self.startup = ctx.Queue(maxsize=1)
        self.sequence = self.input_lock_misses = 0
        self.current = None
        self.process = ctx.Process(target=owned_child, args=(os.getpid(), _run, self.input, self.output,
            self.stop, self.booted, self.startup), name='open-layout-discovery')
        self.process.start()
        if calibration is not None:
            self.seed(calibration, startup_pose, stationary)

    def seed(self, calibration, startup_pose, stationary):
        # A full startup sweep bundle can exceed the spawn pipe's capacity.
        # The queue feeder transmits it without blocking the localization owner.
        self.startup.put_nowait((calibration, startup_pose, stationary))

    def submit(self, saved, fit, accepted):
        scan, stamp, prior = saved
        if len(scan['ranges']) > 8192 or not 0 < scan['time_increment'] < .01:
            return
        ranges = np.asarray(scan['ranges'], dtype=np.float32).tobytes()
        packet = (fit['measurement_t'], accepted, stamp, ranges, scan['angle_min'], scan['angle_increment'],
                  scan['time_increment'], scan['range_min'], scan['range_max'],
                  tuple(prior[k] for k in (3, 4, 5, 2)), tuple(fit['pose']),
                  tuple(fit['quality'].get('sweep_velocity_delta_mps', (0., 0.))))
        if not self.input.put(packet):
            self.input_lock_misses += 1

    def snapshot(self):
        self.sequence, data = self.output.take(self.sequence)
        if data is not None:
            self.current = data
        if not self.stop.is_set() and self.process.exitcode is not None:
            self.current = dict(self.current or {}, ready=True, source_t=0.,
                                worker_error=f'discovery process exited ({self.process.exitcode})')
        return self.current

    def close(self):
        self.stop.set()
        self.process.join(2.)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(1.)
        self.startup.cancel_join_thread()
        self.startup.close()
        return dict(self.snapshot() or {}, producer_lock_misses=self.input_lock_misses,
                    exitcode=self.process.exitcode)
