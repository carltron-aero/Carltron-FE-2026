"""Candidate map updates and output for a sensor-only shadow comparison."""
from collections import deque
from functools import partial
import os

import numpy as np

from continuous_vehicle_motion import constant_twist_motion, continuous_deskew
from curve_async_map import AsyncMapFusion, MapWorker, solve_scan
from curve_map_backed_translation import qualified_map_fit
from lidar_calibration_models_v3 import corrections
from lidar_joint_motion_fit import fit_motion
from lidar_otos_causal_core import rotate, wrap
from lidar_wall_consensus import delta_from_walls, fit_absolute_wall_pose, observe_walls
from lidar_wall_template import SENSOR_X, geometry
from localized_pose_output import QualifiedContinuousPose


def transfer_wall_support(polar, prior, calibration, pose, quality, dt, motion):
    """Recheck a near-threshold transfer fit using direct outer-wall returns."""
    if (quality.get('accepted') or quality.get('reason') != 'motion-fit-quality-or-step'
            or quality.get('p80_residual_mm', np.inf) > 45
            or quality.get('median_residual_mm', np.inf) > 24
            or np.linalg.norm(pose[:2]-prior[:2]) > .020
            or abs(wrap(pose[2]-prior[2])) > np.radians(1.5)):
        return pose, quality
    bearing, ranges = polar[:, :2].T
    dr, da, _, _ = corrections('range-spline-angle', calibration, ranges, bearing)
    bearing = bearing+da
    from lidar_wall_template import SENSOR_X, WALL_AXIS
    shifts, headings = motion
    origins = prior[:2] + rotate(shifts + rotate([SENSOR_X, 0.], headings), prior[2])
    by_wall = [geometry(bearing+headings, prior, wall=np.full(len(polar), i), origins=origins)
               for i in range(4)]
    distances = np.stack([np.where((d > 0) & (edge >= 0), d, np.inf) for d, _, _, _, edge, _ in by_wall])
    wall = np.argmin(distances, axis=0)
    ids = np.arange(len(polar))
    expected = distances[wall, ids]
    cosine = np.stack([v[1] for v in by_wall])[wall, ids]
    edge = np.stack([v[4] for v in by_wall])[wall, ids]
    direct = ((expected > .06) & (expected < 4.25) & (cosine > .40) & (edge > .08)
              & (np.abs(expected-ranges-dr)*cosine < .030))
    support_axes = np.bincount(WALL_AXIS[wall[direct]], minlength=2)
    if min(support_axes) < 15 or np.count_nonzero(direct) < 60:
        return pose, quality
    candidate, support = fit_absolute_wall_pose(
        polar[direct], prior, calibration, beam_motion=(shifts[direct], headings[direct]),
        beam_dt=dt[direct], support_weighting=True)
    if (qualified_map_fit(support) and np.linalg.norm(candidate[:2]-prior[:2]) <= .035
            and np.linalg.norm(candidate[:2]-pose[:2]) <= .028
            and abs(wrap(candidate[2]-pose[2])) <= np.radians(1.)):
        return candidate, dict(support, reason='transfer-open-direct-wall-support')
    return pose, quality


def solve_wall_aware_scan(packet):
    return solve_scan(packet,near_range_raw=True,near_wall_normal=True)


def solve_sweep_motion_scan(packet):
    scan = packet['scan']
    prior = np.asarray(packet['mid_prior'])
    t = packet['midpoint']
    ranges = np.asarray(scan['ranges'])
    ids = np.flatnonzero(np.isfinite(ranges)&(ranges>max(.06,scan['range_min']))&(ranges<scan['range_max']))
    count = len(ids)
    if count>600:
        ids = ids[np.linspace(0,count-1,600,dtype=int)]
    angles = scan['angle_min']+ids*scan['angle_increment']
    ranges = ranges[ids]
    if packet['calibration'] is not None:
        dr,da,_,_ = corrections('range-spline-angle',packet['calibration']['parameters'],ranges,angles)
        ranges,angles = ranges+dr,angles+da
    beam_times = packet['stamp']+(len(scan['ranges'])-1-ids)*scan['time_increment']
    points = np.column_stack((ranges*np.cos(angles)+.0975,ranges*np.sin(angles)))
    points = continuous_deskew(points,beam_times,t,prior)
    pose,quality = fit_motion(points,beam_times-t,prior[:3])
    return dict(received=scan['received'],measurement_t=t,pose=pose.tolist(),
                quality=quality,input_valid_points=count)


def absolute_midpoint_inputs(packet):
    """Build the same numeric sweep for the outer fit and offline wall diagnostics."""
    scan = packet['scan']
    ranges = np.asarray(scan['ranges'])
    indices = np.flatnonzero(np.isfinite(ranges) & (ranges >= max(.059, scan['range_min'])) &
                             (ranges < min(4.25, scan['range_max'])))
    count = len(indices)
    if count > 420:
        indices = indices[np.linspace(0, count - 1, 420, dtype=int)]
    polar = np.column_stack((scan['angle_min'] + indices * scan['angle_increment'],
                             ranges[indices], np.zeros(len(indices))))
    reference = packet['midpoint']
    dt = packet['stamp'] + (len(ranges) - 1 - indices) * scan['time_increment'] - reference
    prior = np.asarray(packet['mid_prior'])
    motion = constant_twist_motion(dt, np.r_[rotate(prior[3:5], -prior[2]), prior[5]])
    return polar, reference, dt, prior, motion, count


def stationary_fit_agrees(candidate, reference, quality):
    return (quality.get('walls', 0) == 4 and qualified_map_fit(quality)
            and np.linalg.norm(candidate[:2]-reference[:2]) <= .010
            and abs(wrap(candidate[2]-reference[2])) <= np.radians(1.))


def stationary_wall_support(polar, prior, calibration, pose, quality, beam_dt, beam_motion=None):
    """Retry a marginal stationary result using direct outer-wall support."""
    if (not quality.get('accepted')
            and quality.get('walls', 0) == 4 and 18 <= quality.get('median_residual_mm', np.inf) <= 20
            and quality.get('p80_residual_mm', np.inf) < 35
            and np.linalg.norm(pose[:2]-prior[:2]) <= .020
            and abs(wrap(pose[2]-prior[2])) <= np.radians(1.5)):
        # Rebalance support by ray incidence after a marginal stationary
        # rejection. The alternate must pass the ordinary fit thresholds
        # and agree with the original four-wall pose.
        alternate, support = fit_absolute_wall_pose(polar, prior, calibration, beam_motion=beam_motion,
                                                     beam_dt=beam_dt, support_weighting=True)
        if stationary_fit_agrees(alternate, pose, support):
            return alternate, dict(support, reason='stationary-open-wall-support')
        # The original residual statistic includes grazing returns and corners.
        # Select beams from the expected wall geometry before measuring error.
        predicted, incidence, _, _, edge, wall = geometry(polar[:, 0], prior)
        direct = (wall < 4) & (incidence > .50) & (edge > .10) & (.06 < predicted) & (predicted < 4.25)
        if np.count_nonzero(direct) >= 40:
            motion = None if beam_motion is None else tuple(component[direct] for component in beam_motion)
            alternate, support = fit_absolute_wall_pose(
                polar[direct], prior, calibration, beam_motion=motion, beam_dt=beam_dt[direct],
                support_weighting=True)
            if stationary_fit_agrees(alternate, pose, support):
                return alternate, dict(support, reason='stationary-open-direct-wall-support')
    return pose, quality


def obstacle_wall_reseed(polar, prior, calibration, motion, dt, dividers, pose, quality):
    """Recover wall association from the measured wall lines on this sweep."""
    if quality['reason'] != 'insufficient-motion-fit-geometry':
        return pose, quality
    bearing, ranges, _ = polar.T
    dr, da, _, _ = corrections('range-spline-angle', calibration, ranges, bearing)
    translation, heading = motion
    points = rotate(np.column_stack(((ranges+dr)*np.cos(bearing+da)+SENSOR_X,
                                     (ranges+dr)*np.sin(bearing+da))), heading)+translation
    rays = points-[SENSOR_X, 0.]
    deskewed = np.column_stack((np.arctan2(rays[:, 1], rays[:, 0]), np.linalg.norm(rays, axis=1), polar[:, 2]))
    walls = [wall for wall in observe_walls(deskewed, points, prior, None)
             if wall.coverage >= 10 and wall.spread >= .55 and wall.scatter <= .032
             and abs(wall.yaw) <= np.radians(4.)]
    correction = delta_from_walls(walls, 'reliable') if len(walls) >= 3 else None
    if (correction is None or np.linalg.norm(correction[:2]) > .18
            or abs(correction[2]) > np.radians(2.)):
        return pose, quality
    # Three outer walls supply an opposing pair as well as a perpendicular
    # reference. Reject the seed if the opposing walls disagree on translation.
    for axis in (0, 1):
        shifts = [wall.shift+wall.lever*correction[2] for wall in walls if wall.axis == axis]
        if shifts and max(shifts)-min(shifts) > .040:
            return pose, quality
    seed = prior+correction
    candidate, check = fit_absolute_wall_pose(polar, seed, calibration, beam_motion=motion,
                                             beam_dt=dt, parking_dividers=dividers)
    change = candidate-prior
    change[2] = wrap(change[2])
    if (not qualified_map_fit(check) or check['walls'] < 3
            or np.linalg.norm(candidate[:2]-seed[:2]) > .035
            or np.linalg.norm(change[:2]) > .18 or abs(change[2]) > np.radians(3.)):
        return pose, quality
    return candidate, dict(check, reason='obstacle-wall-association-recovered',
                           change_xyh=change.tolist(), wall_seed_delta_xyh=correction.tolist(),
                           wall_seed_support=[wall.wall for wall in walls])


def solve_absolute_midpoint_scan(packet, *, joint_motion=True):
    """Run the outer-wall candidate using the onboard state at sweep midpoint."""
    polar, reference, dt, prior, motion, count = absolute_midpoint_inputs(packet)
    calibration = packet['calibration']['parameters']
    dividers = packet.get('parking_dividers')
    pose, quality = fit_absolute_wall_pose(polar, prior[:3], calibration,
                                           beam_motion=motion, beam_dt=dt if joint_motion else None,
                                           parking_dividers=dividers)
    if joint_motion and dividers is not None and not packet.get('open_layout'):
        pose, quality = obstacle_wall_reseed(polar, prior[:3], calibration, motion, dt, dividers, pose, quality)
    if (packet.get('stationary_open_wall_retry') and joint_motion
            and np.hypot(*prior[3:5]) <= .04 and abs(prior[5]) <= np.radians(6.)):
        pose, quality = stationary_wall_support(polar, prior[:3], calibration, pose, quality, dt, motion)
    if joint_motion and os.environ.get('CARLTRON_OPEN_TRANSFER_DIRECT_WALL_SUPPORT') == '1':
        pose, quality = transfer_wall_support(polar, prior[:3], calibration, pose, quality, dt, motion)
    result = dict(received=packet['scan']['received'], measurement_t=reference, pose=pose.tolist(),
                  quality=quality, input_valid_points=count)
    if packet.get('open_layout'):
        if qualified_map_fit(quality):
            from robot_core.open_layout import observe

            bearing, ranges = polar[:, 0], polar[:, 1]
            dr, da, _, _ = corrections('range-spline-angle', calibration, ranges, bearing)
            translation, heading = motion
            origins = pose[:2] + rotate(translation + rotate([SENSOR_X, 0.], heading), pose[2])
            if joint_motion and 'sweep_velocity_delta_mps' in quality:
                origins += dt[:, None] * np.asarray(quality['sweep_velocity_delta_mps'])
            angle = bearing + da + heading + pose[2]
            rays = np.column_stack((np.cos(angle), np.sin(angle)))
            result['open_layout_votes'] = observe(origins, rays, ranges + dr, require_clearance=True)[-1].tolist()
    return result


def with_sweep_prior(packet, bank, *, translation_degraded=False, always=False):
    scan = packet['scan']
    speed = np.hypot(*packet['prior'][3:5])
    if not (always or translation_degraded or speed>=.55):
        return packet
    midpoint = min(scan['received'],packet['stamp']+.5*(len(scan['ranges'])-1)*scan['time_increment'])
    if midpoint>=bank.seed.t:
        packet.update(midpoint=midpoint,mid_prior=bank.at(midpoint).x.tolist())
    return packet


def solve_adaptive_scan(packet):
    if 'midpoint' in packet:
        result = solve_sweep_motion_scan(packet)
        if result['quality']['accepted']:
            return result
        fallback = solve_wall_aware_scan(packet)
        fallback['quality']['joint_rejection'] = result['quality']['reason']
        return fallback
    return solve_wall_aware_scan(packet)


class WallAwareShadowFusion(AsyncMapFusion):
    """Retain the EKF output and record a separate, qualified pose trace."""
    def __init__(self,*args,**kwargs):
        kwargs.setdefault('translation_recovery',True)
        super().__init__(*args,worker_factory=partial(MapWorker,solver=solve_adaptive_scan),**kwargs)
        self.candidate_pose = QualifiedContinuousPose()
        self.candidate_rows = deque(maxlen=self.rows.maxlen)

    def map_packet(self,scan,stamp):
        packet = super().map_packet(scan,stamp)
        quality = self.translation_quality.snapshot() if self.translation_quality else None
        return with_sweep_prior(packet,self.bank,translation_degraded=quality is not None and not quality['translation_used'])

    def process_otos(self,sample,available):
        previous = self.last_source
        super().process_otos(sample,available)
        if self.last_source<=previous:
            return
        quality = self.translation_quality.snapshot() if self.translation_quality else None
        row = self.candidate_pose.update(sample,self.latest,
            translation_qualified=quality is not None and quality['translation_used'])
        if (not self.output_log_period_s or not self.candidate_rows
                or row[0]-self.candidate_rows[-1][0]>=self.output_log_period_s):
            self.candidate_rows.append(row)

    def close(self):
        result = super().close()
        result['wall_aware_candidate_outputs'] = list(self.candidate_rows)
        return result
