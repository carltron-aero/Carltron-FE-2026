"""Candidate map updates and output for a sensor-only shadow comparison."""
from collections import deque
from functools import partial

import numpy as np

from continuous_vehicle_motion import constant_twist_motion, continuous_deskew
from curve_async_map import AsyncMapFusion, MapWorker, solve_scan
from lidar_calibration_models_v3 import corrections
from lidar_joint_motion_fit import fit_motion
from lidar_otos_causal_core import rotate
from lidar_wall_consensus import fit_absolute_wall_pose
from localized_pose_output import QualifiedContinuousPose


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


def solve_absolute_midpoint_scan(packet, *, joint_motion=True):
    """Run the outer-wall candidate using the onboard state at sweep midpoint."""
    polar, reference, dt, prior, motion, count = absolute_midpoint_inputs(packet)
    calibration = packet['calibration']['parameters']
    pose, quality = fit_absolute_wall_pose(polar, prior[:3], calibration,
                                           beam_motion=motion, beam_dt=dt if joint_motion else None)
    return dict(received=packet['scan']['received'], measurement_t=reference, pose=pose.tolist(),
                quality=quality, input_valid_points=count)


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
