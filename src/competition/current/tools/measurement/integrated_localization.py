"""Numeric localization candidate for offline and shadow evaluation."""
from collections import Counter, deque
from functools import partial
import math

import numpy as np

from curve_async_map import AsyncMapFusion, MapWorker, solve_scan
from curve_map_backed_translation import qualified_map_fit
from curve_wall_aware_shadow import solve_absolute_midpoint_scan, with_sweep_prior
from lidar_otos_causal_core import rotate, wrap
from lidar_wall_template import SENSOR_X, WALL_AXIS, WALL_PLANE
from parking_precision_core import MIDPOINT_BLEND_S, MIDPOINT_IMMEDIATE_M, MIDPOINT_CONFIRMED_M
from parking_wall_consensus_replay import WallPolicy, local_otos_at, sweep_wall_quality


SHADOW_CANDIDATE = dict(bridge_motion=True, xy_accel_variance=2.25, parking=True, verified_inner=True)


class IntegratedLocalization(AsyncMapFusion):
    """Fuse released OTOS increments and timestamped LiDAR poses in the lag bank."""

    def __init__(self, *args, quality_weighting=False, agreement=False, parking=False,
                 verified_inner=False, bridge_motion=False, scan_offset_s=0.,
                 receipt_ablation=False, high_speed_legacy=False, fast_fit=False, xy_batch=None, **kwargs):
        super().__init__(*args, worker_factory=partial(MapWorker, solver=solve_integrated_scan),
                         translation_recovery=True, timed_translation=True,
                         map_backed_translation=True, **kwargs)
        self.quality_weighting = quality_weighting
        self.agreement = agreement
        self.bridge_motion = bridge_motion
        self.scan_offset_s = scan_offset_s
        self.receipt_ablation = receipt_ablation
        self.high_speed_legacy = high_speed_legacy
        self.fast_fit = fast_fit
        self.wall_policy = (WallPolicy('carried-verified' if verified_inner else 'carried-outer')
                            if parking else None)
        self.relative = deque(maxlen=128)
        self.map_history = deque(maxlen=5)
        self.xy_batch = xy_batch
        self.pending_xy = []
        self.counts = Counter()
        self.last_lateral_update = -np.inf
        self.publish_bridge_update = False

    def map_packet(self, scan, stamp):
        packet = super().map_packet(scan, stamp + self.scan_offset_s)
        speed = np.linalg.norm(packet['prior'][3:5])
        packet['received_frame_fit'] = self.high_speed_legacy and speed >= .55
        packet['fixed_sweep_motion'] = self.fast_fit and speed >= .55
        packet = with_sweep_prior(packet, self.bank, always=True)
        prior = packet.get('mid_prior', packet['prior'])
        if self.wall_policy and np.linalg.norm(prior[3:5]) < .65:
            sensor = prior[:2] + rotate([SENSOR_X, 0.], prior[2])
            packet['wall_diagnostics'] = [(wall, int(axis)) for wall, axis in enumerate(WALL_AXIS[:4])
                                          if abs(sensor[axis] - WALL_PLANE[wall]) < .37]
        return packet

    def process_otos(self, sample, available):
        if sample.t <= self.last_source:
            return
        self.publish_bridge_update = True
        try:
            processed = super().process_otos(sample, available)
        finally:
            self.publish_bridge_update = False
        if processed is False:
            self.relative.clear()
            self.map_history.clear()
            self.pending_xy.clear()
            return
        quality = self.translation_quality.snapshot()
        if quality['translation_used']:
            self.relative.append(sample)
            return
        self.pending_xy.clear()
        if self.relative:
            self.relative.clear()
            self.map_history.clear()
            if self.wall_policy:
                self.wall_policy.approach.clear()
                self.wall_policy.history.clear()
            self.counts['relative_history_reset'] += 1
    def publish(self, available):
        if self.bridge_motion and self.publish_bridge_update and available - self.last_lateral_update >= .04:
            quality = self.translation_quality.snapshot()
            # At the rear axle the bicycle model has near-zero lateral
            # velocity. Inflate this weak constraint in fast, sharp turns.
            if not quality['translation_used'] and self.last_source - self.last_lateral_update >= .04:
                state = self.bank.at(self.last_source)
                lateral_accel = np.linalg.norm(state.x[3:5]) * abs(state.x[5])
                sigma = .12 + .06 * lateral_accel
                self.bank.add(self.last_source, available, None, [0.], [[sigma**2]])
                self.last_lateral_update = self.last_source
                self.counts['bridge_lateral_updates'] += 1
        super().publish(available)

    def accept_result(self, result, available):
        stamp = result['measurement_t']
        if stamp < self.bank.seed.t or not qualified_map_fit(result['quality']):
            self.pending_xy.clear()
            super().accept_result(result, available)
            return
        state = self.bank.at(stamp)
        pose = np.asarray(result['pose']).copy()
        quality = self.translation_quality.snapshot()
        local = local_otos_at(self.relative, stamp)
        if self.wall_policy and 'wall_reports' in result:
            result = self.wall_policy.update(None, result, state, self.relative)
        xy_sigma = self.profile['map_xy_sigma_m']
        yaw_sigma = math.radians(self.profile['map_yaw_sigma_deg'])
        if self.quality_weighting:
            status = result['quality']
            residual_scale = np.clip((status['p80_residual_mm'] + 5.) / 18., .8, 2.)
            info_scale = np.clip((.18 / min(status['information_eigenvalues'])) ** .35, .85, 2.)
            if not quality['translation_used']:
                # Leave absolute translation authority available in a bridge.
                residual_scale = min(residual_scale, 1.35)
            xy_sigma *= residual_scale
            yaw_sigma *= max(residual_scale, info_scale)
        if self.agreement and local is not None:
            # Transport past fixes to this sweep using released relative motion.
            # Let a coherent recent history attenuate an isolated new fix.
            transported = [old[:2] + rotate(local[:2] - old_local[:2], old[2] - old_local[2])
                           for t, old, old_local in self.map_history if 0 < stamp - t < .23]
            self.map_history.append((stamp, pose.copy(), local))
            if len(transported) >= 2:
                agreeing = np.asarray(transported)
                center = np.median(agreeing, axis=0)
                error = pose[:2] - center
                if np.max(np.linalg.norm(agreeing - center, axis=1)) <= .022:
                    excess = np.linalg.norm(error)
                    if excess > .018:
                        pose[:2] = center + error * max(.25, .018 / excess)
                        xy_sigma *= min(2., excess / .018)
                        self.counts['isolated_map_updates_attenuated'] += 1
        result = dict(result, pose=pose.tolist(), pose_variances=[xy_sigma**2]*2+[yaw_sigma**2])
        if not self.receipt_ablation:
            result.setdefault('support_time', stamp)
        if self.receipt_ablation:
            result['measurement_t'] = result['received']
        if self.xy_batch:
            result = self.batch_translation(result, quality['translation_used'])
        super().accept_result(result, available)

    def batch_translation(self, result, otos_healthy):
        if not otos_healthy:
            self.pending_xy.clear()
            self.counts['batch_direct_bridge_fixes'] += 1
            return result

        stamp = result['measurement_t']
        self.pending_xy = [(t, p) for t, p in self.pending_xy
                           if self.bank.seed.t <= t < stamp and stamp - t <= .28]
        values = np.array(result['pose'][:2])
        variances = list(result['pose_variances'])
        for axis, observation in result.get('normal_observations', {}).items():
            values[axis] = observation['position_m']
            variances[axis] = (.006 + observation['spread_m'])**2
        self.pending_xy.append((stamp, values))
        axes = [2]
        pose = list(result['pose'])
        if len(self.pending_xy) == 3:
            # Recompute each scan's innovation at its own timestamp against
            # the current history. The batch is consumed once, even on rejection.
            residuals = np.array([value - self.bank.at(t).x[:2] for t, value in self.pending_xy])
            current = self.bank.at(stamp).x
            for axis in (0, 1):
                errors = residuals[:, axis]
                if self.xy_batch == 'consistent' and np.ptp(errors) > .024:
                    self.counts[f'batch_axis_{axis}_disagreed'] += 1
                    continue
                pose[axis] = float(current[axis] + np.mean(errors))
                axes.append(axis)
                self.counts[f'batch_axis_{axis}_updated'] += 1
            self.pending_xy.clear()
        return dict(result, pose=pose, pose_variances=variances, measurement_axes=axes, normal_observations={})


def planar_drift_limits(limit, history, stamp, observed, prediction, current, quality, gain):
    """Follow a measured drift across three good midpoint fits within the existing travel cap."""
    if len(history) != 2 or quality['walls'] < 3 or quality['p80_residual_mm'] > 25.:
        return limit
    (older_t, older_offset, older_position), (earlier_t, earlier_offset, earlier_position) = history
    dt0, dt1 = earlier_t-older_t, stamp-earlier_t
    if not (.04 <= dt0 <= .09 and .04 <= dt1 <= .09):
        return limit
    earlier_travel = np.linalg.norm(earlier_position-older_position)
    latest_travel = np.linalg.norm(prediction-earlier_position)
    if min(earlier_travel, latest_travel) < .025:
        return limit
    residual = observed-current
    direction = np.sign(residual)
    progress0 = (earlier_offset-older_offset)*direction
    progress1 = (observed-earlier_offset)*direction
    steady = ((progress0>=.003) & (progress1>=.003) & (abs(progress0*dt1/dt0-progress1)<=.007)
              & (progress1<.35*latest_travel+.002) & (abs(residual)>=.022))
    budget = np.minimum.reduce([np.full(2,.016), .004+np.minimum(progress0,progress1),
                               gain*abs(earlier_offset-current)])
    return np.where(steady, np.maximum(limit,budget), limit)


def persistent_support_limits(limit, history, fit_history, stamp, observed, prediction, current, quality, gain):
    """Keep the travel budget while three recent fits still agree on the correction direction."""
    if len(history) != 2 or len(fit_history) != 2 or any(
            fit['walls'] < 3 or fit['p80_residual_mm'] > 28. for fit in (*fit_history, quality)):
        return limit
    (older_t, older, older_position), (earlier_t, earlier, earlier_position) = history
    if not (.040 <= earlier_t-older_t <= .095 and .040 <= stamp-earlier_t <= .095):
        return limit
    travel = min(np.linalg.norm(prediction-earlier_position), np.linalg.norm(earlier_position-older_position))
    if travel < .020:
        return limit
    residual = observed-current
    direction = np.sign(residual)
    support = np.minimum((older-current)*direction, (earlier-current)*direction)
    eligible = (abs(residual) >= .026) & (support >= .012)
    budget = np.minimum(gain*support, min(.016, .006+.22*travel))
    return np.where(eligible, np.maximum(limit,budget), limit)


class ObstacleTranslationAgreement:
    """Compare independently timestamped moving LiDAR and OTOS displacement."""

    def __init__(self):
        self.raw_otos = deque(maxlen=48)
        self.previous = None
        self.bad_direction = None
        self.good_intervals = 0
        self.blocked = False
        self.events = []

    def observe(self, stamp, available, pose, quality):
        raw = local_otos_at(self.raw_otos, stamp)
        if (raw is None or not 0 <= available-stamp <= .145 or quality['walls'] < 3
                or quality['median_residual_mm'] > 12 or quality['p80_residual_mm'] > 28):
            self.previous = self.bad_direction = None
            self.good_intervals = 0
            return self.blocked
        ready = self.previous
        self.previous = stamp, pose.copy(), raw
        if ready is None:
            return self.blocked
        then, before, previous_raw = ready
        yaw_delta = wrap(pose[2]-before[2])
        map_motion = pose[:2]-before[:2]
        distance = float(np.linalg.norm(map_motion))
        if not (.045 <= stamp-then <= .090 and distance >= .042 and abs(yaw_delta) <= np.radians(9.)):
            self.bad_direction = None
            self.good_intervals = 0
            return self.blocked
        raw_heading = previous_raw[2]+.5*wrap(raw[2]-previous_raw[2])
        otos_motion = rotate(raw[:2]-previous_raw[:2], before[2]+.5*yaw_delta-raw_heading)
        along = float(np.dot(otos_motion, map_motion)/distance)
        shortfall = distance-along
        bad = shortfall >= max(.012, .20*distance) and along > .82*np.linalg.norm(otos_motion)
        confirming = bad and self.bad_direction is not None and np.dot(map_motion,self.bad_direction) > 0
        self.bad_direction = map_motion if bad else None
        agreement = np.linalg.norm(otos_motion-map_motion) <= max(.010, .15*distance)
        self.good_intervals = self.good_intervals+1 if agreement else 0
        blocked = confirming or (self.blocked and self.good_intervals < 3)
        if blocked != self.blocked:
            self.blocked = bool(blocked)
            self.events.append(dict(t=available, midpoint=stamp, blocked=self.blocked,
                                    lidar_travel_m=distance, otos_along_m=along))
        return self.blocked


class MidpointParkingFusion(IntegratedLocalization):
    """Blend fixed, bounded XY alignment while OTOS supplies relative translation."""

    blend_s = MIDPOINT_BLEND_S
    unconfirmed_m = MIDPOINT_IMMEDIATE_M
    confirmed_m = MIDPOINT_CONFIRMED_M
    max_agreement_age_s = .15
    agreement_m = .009
    gain = .80

    def __init__(self, *args, travel_authority=False, planar_drift=False, persistent_support=False,
                 map_observer=None, obstacle_translation_agreement=False, **kwargs):
        super().__init__(*args, bridge_motion=True, xy_accel_variance=2.25, **kwargs)
        self.alignment_start = self.alignment_target = np.zeros(2)
        self.alignment_time = self.seed_time
        self.alignment_history = deque(maxlen=2)
        self.alignment_anchor = None
        self.alignment_otos_healthy = True
        self.travel_authority = travel_authority
        self.planar_drift = planar_drift and travel_authority
        self.persistent_support = persistent_support and self.planar_drift
        self.alignment_fit_history = deque(maxlen=2)
        self.map_observer = map_observer
        self.latest_accepted_map_fit = None
        self.open_layout = None
        self.open_layout_snapshot = None
        self.native_open = None
        self.open_scan_pending = {}
        self.otos_travel = deque(maxlen=256)
        self.otos_travel_total = 0.0
        self.last_travel_sample = None
        self.map_unapplied = None
        self.translation_agreement = ObstacleTranslationAgreement() if obstacle_translation_agreement else None

    def process_otos(self, sample, available):
        if self.translation_agreement is not None and sample.t > self.last_source and sample.t >= self.bank.seed.t:
            self.translation_agreement.raw_otos.append(sample)
        return super().process_otos(sample, available)

    def alignment_at(self, t):
        fraction = np.clip((t-self.alignment_time)/self.blend_s, 0., 1.)
        return self.alignment_start + fraction*(self.alignment_target-self.alignment_start)

    def publication_pose(self, state, available):
        healthy = self.translation_quality.snapshot()['translation_used']
        if not healthy and self.alignment_otos_healthy:
            self.alignment_start = self.alignment_target = self.alignment_at(available)
            self.alignment_time = available
            self.alignment_history.clear()
            self.alignment_fit_history.clear()
        self.alignment_otos_healthy = healthy
        offset = self.alignment_at(available)
        self.map_unapplied = None
        pose, sigma = super().publication_pose(state, available)
        pose = pose.copy()
        pose[:2] += offset
        if self.alignment_anchor is not None:
            stamp, observed_offset = self.alignment_anchor
            age = max(0., available-stamp)
            # The motion bank has no absolute XY factor in this mode. Bound position
            # from the last qualified map anchor, relative-motion uncertainty and unapplied error.
            velocity_variance = float(np.linalg.eigvalsh(state.P[3:5,3:5]).max())
            sigma = math.sqrt(self.profile['map_xy_sigma_m']**2 + velocity_variance*age**2
                              + state.xy_accel_variance*age**3/3)
            self.map_unapplied = float(np.linalg.norm(observed_offset-offset))
            sigma += self.map_unapplied
        return pose, sigma

    def publication_metadata(self, available):
        quality = self.translation_quality.snapshot()
        sample = self.history[-1] if self.history else None
        previous = self.last_travel_sample
        if not quality['translation_used']:
            self.otos_travel.clear()
            self.last_travel_sample = None
        elif sample is not None and (previous is None or sample.t > previous.t):
            if previous is not None:
                distance = math.hypot(sample.x-previous.x, sample.y-previous.y)
                if sample.t-previous.t > .10 or not math.isfinite(distance):
                    self.otos_travel.clear()
                else:
                    self.otos_travel_total += distance
            self.last_travel_sample = sample
            self.otos_travel.append((sample.t, self.otos_travel_total))
        travel = None
        if self.otos_travel and self.last_map is not None and self.otos_travel[0][0] <= self.last_map <= self.otos_travel[-1][0]:
            anchor = next(d for t,d in reversed(self.otos_travel) if t <= self.last_map)
            travel = self.otos_travel_total-anchor
        result = dict(otos_map_travel_m=travel, map_unapplied_m=self.map_unapplied)
        motion_consumer = getattr(self, "motion_history", None) is not None or getattr(self, "publish_motion_anchor", False)
        if motion_consumer and self.last_map is not None and quality["translation_used"]:
            # The published row has already been predicted to the worker's availability
            # time. Supply an independent same-epoch starting point for measured motion.
            # A delayed map observes the field at last_map, before its release time.
            anchor_t = max(self.last_source, self.last_map)
            if self.bank.seed.t <= anchor_t and available-anchor_t <= .12:
                field = self.bank.at(anchor_t).x
                result["motion_anchor"] = (anchor_t, float(field[0]), float(field[1]), float(field[2]))
                result["motion_blend"] = (self.alignment_time, self.blend_s,
                    tuple(map(float,self.alignment_start)), tuple(map(float,self.alignment_target)))
        return result

    def map_packet(self, scan, stamp):
        packet = super().map_packet(scan, stamp)
        if self.open_layout is not None:
            packet['open_layout'] = True
        dividers = getattr(self, 'parking_dividers', None)
        if dividers is not None:
            packet['parking_dividers'] = dividers
        offset = self.alignment_at(scan['received'])
        # A single field translation changes the scan seed without changing sweep motion.
        for key in ('prior', 'mid_prior'):
            if key in packet:
                packet[key][:2] = (np.asarray(packet[key][:2])+offset).tolist()
        if self.native_open is not None and 'mid_prior' in packet:
            packet['stationary_open_wall_retry'] = True
            self.open_scan_pending[scan['received']] = (scan, packet['stamp'], packet['mid_prior'])
            while len(self.open_scan_pending) > 4:
                del self.open_scan_pending[next(iter(self.open_scan_pending))]
        return packet

    def accept_result(self, result, available):
        stamp = result['measurement_t']
        native_scan = self.open_scan_pending.pop(result['received'], None)
        if stamp < self.bank.seed.t or not qualified_map_fit(result['quality']):
            quality = dict(result['quality'])
            if quality.get('accepted'):
                quality.update(accepted=False, reason='map-fit-unqualified')
            super().accept_result(dict(result, quality=quality), available)
            self._observe_open_layout(stamp, available, ())
            return
        measurement = np.asarray(result['pose'], dtype=float)
        if not np.isfinite(measurement).all() or not stamp <= result['received'] <= available:
            raise ValueError('Invalid midpoint parking observation')
        if self.translation_agreement is not None:
            self.translation_quality.map_displacement_disagreement = self.translation_agreement.observe(
                stamp, available, measurement, result['quality'])
        open_votes = result.get('open_layout_votes', ())
        self._observe_open_layout(stamp, available, open_votes)
        current = self.alignment_at(available)
        if not self.translation_quality.snapshot()['translation_used']:
            measurement[:2] -= current
            self.alignment_anchor = None
            super().accept_result(dict(result, pose=measurement.tolist()), available)
        else:
            prediction = self.bank.at(stamp).x[:2]
            observed = measurement[:2]-prediction
            residual = observed-current
            support = np.zeros(2)
            for earlier, pos, prior in self.alignment_history:
                if not 0 < stamp-earlier <= self.max_agreement_age_s:
                    continue
                tolerance = self.agreement_m + (.10*abs(prediction-prior) if self.travel_authority else 0.)
                support = np.maximum(support, np.where(abs(pos-observed) <= tolerance,
                                      (pos-current)*np.sign(residual), 0.))
            confirms = support >= .001
            confirmed_limit = self.confirmed_m
            if self.travel_authority and self.alignment_history:
                travel = abs(prediction-self.alignment_history[-1][2])
                confirmed_limit = np.minimum.reduce([np.full(2,.016), self.confirmed_m+.10*travel,
                                                     np.maximum(self.confirmed_m,self.gain*support)])
            limit = np.where(confirms, confirmed_limit, self.unconfirmed_m)
            if self.planar_drift:
                drift_limit = planar_drift_limits(limit, self.alignment_history, stamp, observed, prediction,
                                                  current, result['quality'], self.gain)
                used_drift = (drift_limit>limit).tolist()
                limit = drift_limit
            if self.persistent_support:
                retained_limit = persistent_support_limits(limit, self.alignment_history, self.alignment_fit_history,
                                                           stamp, observed, prediction, current, result['quality'], self.gain)
                used_persistent = (retained_limit>limit).tolist()
                limit = retained_limit
                self.alignment_fit_history.append(result['quality'])
            if self.map_xy_limit_m is not None:
                limit = np.minimum(limit, self.map_xy_limit_m)
            step = np.clip(self.gain*residual, -limit, limit)
            self.alignment_history.append((stamp, observed, prediction))
            self.alignment_anchor = stamp, observed
            self.alignment_start, self.alignment_target, self.alignment_time = current, current+step, available
            super().accept_result(dict(result, measurement_axes=[2]), available)
            self.scans[-1].update(blend_step_xy_m=step.tolist(), blend_confirmed_xy=confirms.tolist())
            if self.planar_drift:
                self.scans[-1]['blend_planar_drift_xy'] = used_drift
            if self.persistent_support:
                self.scans[-1]['blend_persistent_support_xy'] = used_persistent
        self.scans[-1]['map_fit_pose_m_rad'] = result['pose']
        if self.open_layout is not None:
            self.scans[-1]['open_layout_votes'] = list(open_votes)
        self.latest_accepted_map_fit = (
            stamp, tuple(result['pose']), int(result['quality'].get('points', 0)),
            int(result['quality'].get('walls', 0)), float(result['quality'].get('median_residual_mm', 0.)),
        )
        if native_scan is not None and self.scans[-1]['accepted']:
            self.native_open.submit(native_scan, result, available)
        if self.map_observer is not None and self.scans[-1]['accepted']:
            self.map_observer(self.last_map, self.latest)

    def _observe_open_layout(self, stamp, available, votes):
        if self.open_layout is not None and self.open_layout.update(stamp, available, votes or (0, 0, 0, 0)):
            self.open_layout_snapshot = self.open_layout.snapshot()

    def close(self):
        result = super().close()
        if self.native_open is not None:
            result['native_open_discovery'] = self.native_open.close()
        result['map_translation_policy'] = dict(blend_s=self.blend_s, immediate_m=self.unconfirmed_m,
                                                confirmed_m=self.confirmed_m, vote='2-of-3 per axis',
                                                experimental_travel_authority=self.travel_authority,
                                                experimental_planar_drift=self.planar_drift,
                                                experimental_persistent_support=self.persistent_support)
        if self.translation_agreement is not None:
            result['obstacle_translation_agreement'] = self.translation_agreement.events
        return result


def solve_integrated_scan(packet):
    if 'midpoint' not in packet:
        return dict(received=packet['scan']['received'], measurement_t=packet['scan']['received'],
                    pose=list(packet['prior'][:3]), quality=dict(accepted=False, reason='sweep-history'),
                    input_valid_points=0)
    if packet['received_frame_fit']:
        result = solve_scan(packet)
        result['measurement_t'] = result['received']
        result['support_time'] = packet['midpoint']
        return result
    result = solve_absolute_midpoint_scan(packet, joint_motion=not packet['fixed_sweep_motion'])
    if result['quality']['accepted']:
        result['wall_reports'] = {}
        if packet.get('wall_diagnostics'):
            result['wall_reports'] = sweep_wall_quality(packet, result, np.asarray(result['pose']),
                                                        packet['wall_diagnostics'])
    return result
