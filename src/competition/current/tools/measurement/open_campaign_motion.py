"""Lab-only bridge from an Open mission finish to a checked, low-speed transfer."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import math
import traceback
from pathlib import Path
import threading

import numpy as np

from curve_pilot_core import arc_pose
from plan_open_campaign import (Bay, LANDING_POSITION_TOLERANCE_M, LONG_RETURN_SPEED, Position, RETURN_MARGIN, SECTIONS,
                                START_BOX_CLEARANCE, START_BOX_HEADING_DEG, TIGHT_RETURN_GAP, TIGHT_RETURN_SPEED,
                                gap, island, landing_cap,
                                local_start_landing, physical_shapes, plan_return, rotate_pose, staging_target,
                                trial_brake_confirmed, wrap)
from robot_core.competition_parking import BODY
from robot_core.navigation_steering import steering_from_curvature
from robot_core.perception import (Pose, _lidar_points_to_robot_frame, anchor_for_display_pose,
                                   local_to_display_pose)


TRANSFER_SCAN_AGE = .17
BRAKE_DELAY_S = .12
BRAKE_DECELERATION_MPS2 = .65
REAR_FIN_HALF_ANGLE_RAD = math.radians(3.)
BODY_SCAN_PAD_M = .010
NOSE_PROBE_HALF_WIDTH_M = .030
NOSE_PROBE_LENGTH_M = .050
_body = np.asarray(BODY)
_body_edges = np.roll(_body, -1, axis=0)-_body
_winding = np.sign(np.sum(_body[:, 0]*_body_edges[:, 1]-_body[:, 1]*_body_edges[:, 0]))
_outward = _winding*np.column_stack((_body_edges[:, 1], -_body_edges[:, 0]))
_outward /= np.linalg.norm(_outward, axis=1)[:, None]
_body_limits = np.max(_body @ _outward.T, axis=0)+BODY_SCAN_PAD_M
_rear, _nose = _body[:, 0].min(), _body[:, 0].max()
_half_width = abs(_body[:, 1]).max()


def unobstructed_beams(points_lidar, lidar_heading_deg=0.):
    """Reject the physically shadowed rear sector of the LiDAR."""
    rear = np.arctan2(points_lidar[:, 1], points_lidar[:, 0])+math.radians(lidar_heading_deg)-math.pi
    return np.abs((rear+math.pi) % math.tau-math.pi) > REAR_FIN_HALF_ANGLE_RAD


def recovery_start_hint(specification):
    resume = specification.get('resume')
    if resume is None:
        return None
    case = specification['cases'][max(0, resume['index'])]
    side = resume.get('frame_side', case['side_index'])
    x, y, heading = rotate_pose(resume['pose'], -side % 4)
    return Pose(x=x-1.5, y=y-1.5, h=math.degrees(heading)), resume.get('source_direction', case['direction'])


def body_blocked(points, poses):
    """Check live endpoints against the body and short nose probe."""
    return body_obstruction(points, poses) is not None


def body_obstruction(points, poses):
    for x, y, h in poses:
        dx, dy = points[:, 0]-x, points[:, 1]-y
        c, s = math.cos(h), math.sin(h)
        along, lateral = c*dx+s*dy, -s*dx+c*dy
        candidates = np.flatnonzero((along >= _rear-BODY_SCAN_PAD_M)
                                    & (along <= _nose+NOSE_PROBE_LENGTH_M)
                                    & (abs(lateral) <= _half_width+BODY_SCAN_PAD_M))
        if len(candidates) >= 3:
            local = np.column_stack((along[candidates], lateral[candidates]))
            body = np.all(local @ _outward.T <= _body_limits, axis=1)
            nose = (local[:,0] >= _nose) & (abs(local[:,1]) <= NOSE_PROBE_HALF_WIDTH_M)
            hits = candidates[body | nose]
            if len(hits) >= 3:
                return dict(swept_pose=[float(x), float(y), float(h)], count=len(hits), points_m=points[hits][:16].tolist())
    return None


class TransferFollower:
    def __init__(self, leg, bounds):
        self.leg = leg
        self.bounds = bounds
        self.path = np.asarray(leg.points)
        self.s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(self.path[:, :2], axis=0), axis=1))]
        self.exit_curvature = wrap(self.path[-1, 2]-self.path[-2, 2])/(self.leg.travel*(self.s[-1]-self.s[-2]))
        self.return_speed = None
        if leg.phase == 'forward_return' and leg.speed_mps == LONG_RETURN_SPEED:
            # Slow for a tight connector or corridor without carrying its
            # speed limit around the rest of the field.
            heading = np.unwrap(self.path[:, 2])
            turn = abs(np.interp(self.s+.14, self.s, heading) - np.interp(self.s-.14, self.s, heading))
            turn_limit = math.radians(34. if leg.race_outer_profile else 8.)
            cruise_speed = leg.speed_mps if leg.race_outer_profile else .55
            profile = np.where(turn <= turn_limit, cruise_speed, .45)
            tight = np.array([gap(p, bounds) < TIGHT_RETURN_GAP for p in self.path])
            profile[tight] = TIGHT_RETURN_SPEED
            for i in range(len(profile)-2, -1, -1):
                reachable = math.sqrt(profile[i+1]**2 + 2*BRAKE_DECELERATION_MPS2*(self.s[i+1]-self.s[i]))
                profile[i] = min(profile[i], reachable)
            if leg.race_outer_profile:
                for i in range(1, len(profile)):
                    reachable = math.sqrt(profile[i-1]**2 + 2*.85*(self.s[i]-self.s[i-1]))
                    profile[i] = min(profile[i], reachable)
            self.return_speed = profile
        self.index = 0
        self.obstruction = None

    def command(self, pose, speed, points):
        self.obstruction = None
        lo = max(0, self.index-3)
        hi = min(len(self.s), int(np.searchsorted(self.s, self.s[self.index]+.20))+1)
        errors = np.linalg.norm(self.path[lo:hi, :2]-pose[:2], axis=1)
        near = lo+int(np.argmin(errors))
        if errors[near-lo] > .038 or abs(wrap(pose[2]-self.path[near, 2])) > math.radians(17.):
            return 'tracking_error', 0., 0.
        if gap(pose, self.bounds) < .024:
            return 'wall_clearance', 0., 0.
        self.index = max(self.index, near)
        end = self.path[-1]
        dx, dy = end[:2]-pose[:2]
        remaining = self.s[-1]-self.s[self.index]
        end_along = self.leg.travel*(math.cos(end[2])*dx+math.sin(end[2])*dy)
        if remaining < .055:
            remaining = min(remaining, end_along)
        brake_lead = max(.007, .065*speed+speed**2/(2.*.90))
        if (self.leg.phase == 'turnaround' and remaining <= .015 and self.endpoint_ok(pose)
                and abs(wrap(pose[2]-end[2])) <= math.radians(4.)):
            return 'endpoint', 0., 0.
        if remaining <= brake_lead:
            return 'endpoint', 0., 0.
        target_speed = min(landing_cap(remaining, self.leg.speed_mps), .075+1.2*remaining)
        if self.return_speed is not None:
            station = self.s[self.index] + BRAKE_DELAY_S*max(speed, target_speed)
            target_speed = min(target_speed, np.interp(station, self.s, self.return_speed))
        # The planner already checks the full path against the field geometry.
        # Keep the live check local to the measured body and the nose.
        self.obstruction = body_obstruction(points, (pose,))
        if self.obstruction is not None:
            return 'range_obstruction', 0., 0.
        lookahead = (.050 if self.leg.phase == 'turnaround' else .075)+.13*min(.60, speed)
        if self.leg.race_outer_profile:
            cruise_lookahead = .14 + .20*min(.70, speed)
            blend = max(0., min(1., (remaining-.25)/.25))
            lookahead += blend*(cruise_lookahead-lookahead)
        target_s = self.s[self.index]+lookahead
        # Keep the last arc's curvature through the end of the steering
        # horizon. The longitudinal governor still stops at the checked endpoint.
        overshoot = max(0., target_s-self.s[-1])*self.leg.travel
        if overshoot:
            tx, ty, _ = arc_pose(*end, overshoot, self.exit_curvature)
        else:
            tx = np.interp(target_s, self.s, self.path[:, 0])
            ty = np.interp(target_s, self.s, self.path[:, 1])
        dx, dy = tx-pose[0], ty-pose[1]
        lateral = -math.sin(pose[2])*dx+math.cos(pose[2])*dy
        max_curvature = 1./(.235 if self.leg.phase == 'turnaround' else .25)
        curvature = 2.*lateral/max(.0025, dx*dx+dy*dy)
        if remaining < .18 and (self.leg.phase in ('forward_landing', 'reverse_landing') or abs(self.exit_curvature) < .03):
            cross = math.cos(end[2])*(end[1]-pose[1])-math.sin(end[2])*(end[0]-pose[0])
            aim = end[2]+math.atan2(self.leg.travel*cross, .32)
            curvature = self.leg.travel*wrap(aim-pose[2])/.09
        curvature = max(-max_curvature, min(max_curvature, curvature))
        return 'ok', self.leg.travel*target_speed, curvature

    def endpoint_ok(self, pose):
        goal = self.path[-1]
        return (math.dist(pose[:2], goal[:2]) <= LANDING_POSITION_TOLERANCE_M
                and abs(wrap(pose[2]-goal[2])) <= math.radians(7.))


class OpenCampaignMotion:
    """Own only the between-mission state. The normal planner owns every scored lap."""

    def __init__(self, specification, event_path):
        self.widths = tuple(specification['widths_m'][s] for s in SECTIONS)
        self.bounds = island(self.widths)
        self.cases = specification['cases']
        self.return_to_start = specification.get('return_to_start', False)
        if self.widths not in physical_shapes() or not 1 <= len(self.cases) <= 64:
            raise ValueError('Invalid Open campaign layout or length')
        self.events = Path(event_path)
        self.resume = specification.get('resume')
        self.transfer_only = bool(specification.get('transfer_only'))
        if self.transfer_only and (not self.resume or self.resume['index'] != -1 or len(self.cases) != 1):
            raise ValueError('A standalone transfer needs one destination and a verified finish')
        self.source_direction = self.resume.get('source_direction') if self.transfer_only else None
        self.index = self.resume['index'] if self.resume else 0
        self.frame_side = self.resume.get('frame_side', self.cases[self.index]['side_index']) if self.resume else self.cases[0]['side_index']
        self.phase = 'start'
        self.samples = deque(maxlen=12)
        self.epoch_lock = threading.Lock()
        self.plan_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='open-return-plan')
        self.future = None
        self.legs = deque()
        self.follower = None
        self.deadline = None
        self.transfer_target = None
        self.completed_turns = 0
        self.turn_dock = None
        self.recover_turn = False
        self.resume_landing = False
        self.resume_corner = False
        self.retried = False
        self.landing_retried = False
        self.blocked_since = None
        self.transfer_paused = False
        self.clear_sweeps = 0
        self.clear_sweep_t = 0.
        self.retry_station = None
        self.failure = ''
        self.scan_stamp = 0.
        self.scan_points = None

    @property
    def transferring(self):
        return self.phase in ('verify', 'settle', 'transfer', 'endpoint', 'recover', 'rearm')

    @property
    def done(self):
        return self.phase in ('done', 'held')

    def event(self, kind, now, **detail):
        row = dict(kind=kind, t=now, index=self.index, **detail)
        with self.events.open('a', encoding='utf-8') as handle:
            handle.write(json.dumps(row, allow_nan=False)+'\n')

    def hold(self, perception, now, reason, **detail):
        self.failure = reason
        self.phase = 'held'
        command = perception.shared.update_competition_wait_command(reason, now)
        self.event('held', now, reason=reason, **detail)
        return command

    def close(self):
        self.plan_pool.shutdown(wait=True, cancel_futures=True)

    def rearm(self, perception, clock):
        """Restart localization from the runtime's main thread while braked."""
        if self.phase != 'rearm':
            return
        shared = perception.shared
        with self.epoch_lock:
            if perception.competition_estimator is not None:
                perception.competition_estimator.reset()
            now = clock()
            self.index += 1
            self.frame_side = self.transfer_target['side_index']
            self.scan_stamp = 0.
            perception._competition_measurement_started = False
            with shared.lock:
                shared.race_timing['run_start_t'] = 0.
            shared.update_competition_start_state(dict(trigger_t=now, state='start_delay',
                                                        processing_allowed=False, drive_logic_allowed=False))
            self.event('trial_rearmed', now, case=self.transfer_target['id'], pose=self.rearm_pose)
            self.phase, self.deadline = 'start', now+20.

    def pause_transfer(self):
        if self.phase == 'transfer' and not self.transfer_paused:
            self.transfer_paused = True
            self.samples.clear()
            self.clear_sweeps = 0
            self.clear_sweep_t = 0.

    def _rest(self, perception, pose, field, now):
        brake = perception.shared.drivebase_brake_since
        since = brake(now) if brake else None
        if (since is None or now-since < .15 or not 0. <= now-pose.t <= .12
                or not 0. <= pose.map_age_s < .20 or math.hypot(pose.vx, pose.vy) > .025 or abs(pose.vh) > 6.):
            self.samples.clear()
            return False
        if self.samples and pose.t-self.samples[-1]['t'] > .10:
            self.samples.clear()
        if not self.samples or pose.t-self.samples[-1]['t'] >= .022:
            self.samples.append(dict(t=pose.t, pose=field, map_age_s=pose.map_age_s,
                                     speed_mps=math.hypot(pose.vx, pose.vy), yaw_rate_rad_s=math.radians(pose.vh)))
        return len(self.samples) >= 5 and self.samples[-1]['t']-self.samples[0]['t'] >= .15

    def _start_matches(self, field, case):
        local = rotate_pose(field, -case['side_index'] % 4)
        box = Bay.outline(Position(*local))
        xlo = 1.+.5*(case['column']-1)
        row_lo, row_hi = dict(outer=(.2,.4), middle=(.4,.6), inner=(.6,1.))[case['row']]
        return (abs(wrap(field[2]-case['rear_axle_pose_m_rad'][2])) <= math.radians(START_BOX_HEADING_DEG)
                and all(xlo <= x <= xlo+.5 and row_lo <= y <= row_hi for x, y in box)
                and min(x for x, _ in box)-xlo <= .10 and gap(field, self.bounds) >= START_BOX_CLEARANCE)

    def _scan(self, perception, pose, scan, now):
        stamp = scan.end_t or scan.t
        if getattr(scan, 'received_t', 0.):
            if scan.received_t > now:
                return None
            # Beam timing may use a calibrated offset into the future. A
            # sweep's freshness cannot begin later than its physical receipt.
            stamp = min(stamp, scan.received_t)
        if not 0. <= now-stamp < TRANSFER_SCAN_AGE or scan.reference_local_pose is None:
            return None
        if stamp < self.scan_stamp:
            return None
        if stamp != self.scan_stamp:
            at = perception.shared.pose_at(pose.t)
            display = Pose(t=pose.t, x=pose.x, y=pose.y, h=pose.h)
            ref = local_to_display_pose(scan.reference_local_pose, anchor_for_display_pose(at, display))
            if scan.deskewed and scan.reference_pose is not None:
                # The production scan already uses one pose per beam. Recover
                # its points relative to the old midpoint, then apply the
                # current accepted field reference and campaign rotation.
                bx, by = (np.asarray(scan.points_field)-(scan.reference_pose.x, scan.reference_pose.y)).T
                bearing = ref.h-scan.reference_pose.h
            else:
                if math.hypot(pose.vx, pose.vy) > .04 or abs(pose.vh) > 6.:
                    return None
                bx, by = _lidar_points_to_robot_frame(scan.points_lidar, perception.args)
                bearing = ref.h
            lidar_points = np.asarray(scan.points_lidar)
            if lidar_points.shape != (len(bx), 2):
                return None
            finite = (np.isfinite(bx) & np.isfinite(by)
                      & unobstructed_beams(lidar_points, perception.args.lidar_offset_h))
            if np.count_nonzero(finite) < 40:
                return None
            bx, by = bx[finite], by[finite]
            x, y, _ = rotate_pose((ref.x+1.5, ref.y+1.5, 0.), self.frame_side)
            h = math.radians(bearing)-self.frame_side*math.pi/2
            c, s = math.cos(h), math.sin(h)
            self.scan_points = np.column_stack((x+c*bx-s*by, y+s*bx+c*by))
            self.scan_stamp = stamp
        return self.scan_points

    @staticmethod
    def publish_transfer(perception, now, stamp, speed, curvature, phase=None):
        shared, args = perception.shared, perception.args
        steer = steering_from_curvature(curvature, args.navigation_wheelbase_m, args.navigation_max_steer_deg,
                                       -1. if args.drive_command_steering_sign < 0. else 1.)
        command = dict(enabled=True, preview_only=True, status='open_transfer', source='open_transfer', reason='ok',
                       t=now, transfer_scan_t=stamp, target_speed_mps=speed, raw_target_speed_mps=speed,
                       steering_deg=steer, steering_norm=steer/args.navigation_max_steer_deg,
                       curvature=curvature, direct_drive_power=None, allow_reverse=speed < 0., brake=False,
                       brake_level=0., deadman_required=True)
        if phase in ('turnaround', 'reverse_corner_alignment'):
            command['transfer_velocity_profile'] = 'turnaround_reverse' if speed < 0. else 'turnaround_forward'
        elif speed < 0. or phase in ('forward_landing', 'landing_alignment'):
            command['transfer_velocity_profile'] = 'straight'
        with shared.lock:
            shared._publish_drive_preview_locked(command)
        return command

    def before_plan(self, perception, pose, initial, scan, now, layout):
        shared = perception.shared

        def brake(reason):
            return shared.update_competition_wait_command(reason, now)

        if self.done:
            return brake('open_campaign_stopped')
        if self.phase == 'rearm':
            return brake('open_campaign_rearm')
        field = rotate_pose((pose.x+1.5, pose.y+1.5, math.radians(pose.h)), self.frame_side)
        case = self.cases[max(0, self.index)]
        direction = self.source_direction or case['direction']
        sections = (layout or {}).get('sections', {})
        relative_widths = self.widths[self.frame_side:]+self.widths[:self.frame_side]
        expected = {side: 'close' if width == .60 else 'far'
                    for side, width in zip(SECTIONS, relative_widths, strict=True)}
        if self.phase == 'start':
            if (initial.get('race_mode') != 'free' or initial.get('navigation_direction') != direction
                    or any(item['classification'] not in ('unknown', expected[side]) for side, item in sections.items())):
                return self.hold(perception, now, 'open_campaign_start_mismatch')
            if self.resume:
                prior = self.resume['pose']
                target = (self.cases[self.index+1] if self.index+1 < len(self.cases) else
                          case if self.return_to_start else staging_target())
                clearance_ok = gap(field, self.bounds) >= RETURN_MARGIN
                if not clearance_ok and target['direction'] == direction and 'row' in target:
                    clearance_ok = (self._start_matches(field, target)
                                    or local_start_landing(field, target['rear_axle_pose_m_rad'], self.bounds) is not None)
                if (math.dist(field[:2], prior[:2]) > .05 or abs(wrap(field[2]-prior[2])) > math.radians(7.)
                        or not clearance_ok):
                    return self.hold(perception, now, 'open_transfer_resume_pose_mismatch')
                self.transfer_target = target
                self.completed_turns = self.resume.get('completed_turns', 0)
                self.turn_dock = self.resume.get('turn_dock')
                self.recover_turn = self.resume.get('recover_turn', False)
                self.resume_landing = self.resume.get('resume_landing', False)
                self.resume_corner = self.resume.get('resume_corner', False)
                self.phase, self.deadline = 'settle', now+55.
                self.resume = None
                start = shared.competition_start_snapshot()
                self.event('transfer_resumed', now, case=case['id'], pose=field, trigger_t=start.get('trigger_t'))
                return brake('open_transfer_brake_before_planning')
            if not self._start_matches(field, case):
                return self.hold(perception, now, 'open_campaign_start_mismatch')
            self.phase = 'race'
            self.deadline = now+60.
            start = shared.competition_start_snapshot()
            self.event('trial_started', now, case=case['id'], pose=field, relative_widths=case['relative_widths_m'],
                       trigger_t=start.get('trigger_t'), measurement_start_t=start.get('measurement_start_t'))
            return None
        if self.phase == 'race':
            if shared.smart_parking.get('state') != 'free_race_done':
                return None
            timing = shared.race_timing_snapshot()
            keys = ('initialization_time_s', 'lap1_time_s', 'lap2_time_s', 'free_lap3_to_stationary_s',
                    'total_to_free_stationary_s', 'full_gate_pass_count')
            trigger_t = shared.competition_start_snapshot().get('trigger_t')
            elapsed = now-trigger_t if trigger_t else None
            self.event('trial_finished', now, case=case['id'], pose=field,
                       race_timing=dict({key: timing.get(key) for key in keys},
                                        start_to_confirmed_finish_s=elapsed))
            self.phase, self.deadline = 'verify', now+55.
            self.blocked_since = now
        if self.phase == 'verify':
            if (now-(layout or {}).get('source_t', 0.) > .25 or any(
                    sections.get(side, {}).get('classification') != want or sections[side].get('caution')
                    for side, want in expected.items())):
                if now-self.blocked_since < 2.:
                    return brake('open_transfer_wait_for_layout')
                return self.hold(perception, now, 'open_transfer_physical_layout_unverified')
            self.transfer_target = (self.cases[self.index+1] if self.index+1 < len(self.cases)
                                    else case if self.return_to_start else staging_target())
            self.phase = 'settle'
            self.blocked_since = None
            self.samples.clear()
            self.retried = False
            self.landing_retried = False
            return brake('open_transfer_brake_before_planning')
        if self.phase in ('settle', 'recover'):
            if not self._rest(perception, pose, field, now):
                return brake('open_transfer_wait_for_rest')
            if self.phase == 'settle' and self.index+1 < len(self.cases) and trial_brake_confirmed(
                    tuple(self.samples), self.transfer_target, self.widths, now):
                self.event('transfer_start_box_qualified', now, case=self.transfer_target['id'], pose=field)
                if self.transfer_only:
                    self.phase = 'done'
                    self.event('campaign_finished', now, pose=field)
                    return brake('open_campaign_complete')
                command = brake('open_campaign_rearm')
                with self.epoch_lock:
                    self.rearm_pose = field
                    self.phase, self.deadline = 'rearm', now+20.
                return command
            if self.future is None:
                self.future = self.plan_pool.submit(plan_return, field, direction, self.transfer_target,
                                                    self.widths, completed_turns=self.completed_turns,
                                                    turn_dock=self.turn_dock, recover_turn=self.recover_turn,
                                                    resume_landing=self.resume_landing, resume_corner=self.resume_corner)
                return brake('open_transfer_planning')
            if not self.future.done():
                return brake('open_transfer_planning')
            result, self.future = self.future, None
            try:
                self.legs = deque(result.result())
            except ValueError as error:
                return self.hold(perception, now, str(error))
            except Exception as error:
                traceback.print_exc()
                return self.hold(perception, now, 'open_transfer_planner_failed',
                                 error=str(error), pose=field)
            dock = self.turn_dock or next((leg.points[0] for leg in self.legs if leg.phase == 'turnaround'), None)
            self.completed_turns = 0
            self.turn_dock = None
            self.recover_turn = False
            self.resume_landing = False
            self.resume_corner = False
            self.event('transfer_planned', now, phases=[leg.phase for leg in self.legs],
                       min_gap_m=min(leg.minimum_gap_m for leg in self.legs), turn_dock=dock)
            self.phase = 'transfer'
        if self.phase == 'endpoint':
            if not self._rest(perception, pose, field, now):
                return brake('open_transfer_wait_for_endpoint_rest')
            start_landing = not self.legs and (self.index+1 < len(self.cases) or self.return_to_start)
            endpoint_ok = self.follower.endpoint_ok(field)
            zone_ok = not start_landing or trial_brake_confirmed(tuple(self.samples), self.transfer_target, self.widths, now)
            if not (endpoint_ok and zone_ok):
                goal = tuple(self.follower.path[-1])
                reverse_approach = (self.follower.leg.phase == 'reverse_alignment' and len(self.legs) == 1
                                    and self.legs[0].phase == 'forward_landing')
                if ((not self.legs or reverse_approach) and not self.landing_retried
                        and self.transfer_target['direction'] == direction
                        and math.dist(field[:2], goal[:2]) <= .08
                        and abs(wrap(field[2]-goal[2])) <= math.radians(12.)):
                    self.landing_retried = True
                    self.phase = 'recover'
                    self.follower = None
                    self.resume_landing = reverse_approach
                    self.samples.clear()
                    self.event('transfer_landing_retry', now, pose=field, goal=goal)
                    return brake('open_transfer_correct_landing')
                reason = 'open_transfer_start_zone_unqualified' if endpoint_ok else 'open_transfer_endpoint_error'
                return self.hold(perception, now, reason, pose=field, goal=goal)
            self.follower = None
            if self.legs:
                self.phase = 'transfer'
            elif self.index+1 < len(self.cases) and not self.transfer_only:
                command = brake('open_campaign_rearm')
                with self.epoch_lock:
                    self.rearm_pose = field
                    self.phase, self.deadline = 'rearm', now+20.
                return command
            else:
                self.phase = 'done'
                self.event('campaign_finished', now, pose=field)
                return brake('open_campaign_complete')
        if self.follower is None:
            self.follower = TransferFollower(self.legs.popleft(), self.bounds)
            self.retry_station = None
            leg = self.follower.leg
            self.deadline = now + max(12., 5. + 2.*leg.distance_m/leg.speed_mps)
        points = self._scan(perception, pose, scan, now)
        fresh = points is not None and 0. <= pose.map_age_s < .20
        if not fresh:
            self.pause_transfer()
            self.clear_sweeps = 0
            self.clear_sweep_t = 0.
        # Brake receipt and map-supported rest can qualify while the raw
        # obstacle scan is between updates. Motion still requires both.
        rested = not self.transfer_paused or self._rest(perception, pose, field, now)
        if not fresh:
            return brake('open_transfer_wait_for_fresh_lidar')
        if not rested:
            return brake('open_transfer_wait_for_recovery_rest')
        reason, speed, curvature = self.follower.command(field, math.hypot(pose.vx, pose.vy), points)
        if reason == 'endpoint':
            self.phase = 'endpoint'
            self.samples.clear()
            return brake('open_transfer_endpoint')
        if reason == 'tracking_error' and not self.retried and self.follower.leg.phase != 'turnaround':
            # The actual heading must still agree with the original direction
            # before the planner can rebuild a return from this measured stop.
            if self.transfer_target['direction'] == case['direction']:
                self.retried = True
                self.phase = 'recover'
                self.follower = None
                self.samples.clear()
                self.event('transfer_brake_replan', now, reason=reason, pose=field)
                return brake('open_transfer_recover_tracking')
        if reason == 'range_obstruction':
            if self.blocked_since is None:
                self.event('transfer_obstruction', now, pose=field, scan_t=self.scan_stamp,
                           **self.follower.obstruction)
            self.blocked_since = self.blocked_since or now
            self.clear_sweeps = 0
            self.clear_sweep_t = 0.
            station = self.follower.s[self.follower.index]
            repeated_without_motion = self.retry_station is not None and station-self.retry_station < .025
            if now-self.blocked_since <= 2. and not repeated_without_motion:
                self.pause_transfer()
                return brake('open_transfer_live_obstruction')
        if reason != 'ok':
            return self.hold(perception, now, reason, pose=field, phase=self.follower.leg.phase,
                             goal=self.follower.path[-1].tolist(), obstruction=self.follower.obstruction)
        if self.transfer_paused:
            if self.scan_stamp > self.clear_sweep_t:
                self.clear_sweep_t = self.scan_stamp
                self.clear_sweeps += 1
            if self.clear_sweeps < 3:
                return brake('open_transfer_wait_for_clear_sweeps')
            self.retry_station = self.follower.s[self.follower.index]
        self.blocked_since = None
        self.transfer_paused = False
        return self.publish_transfer(perception, now, self.scan_stamp, speed, curvature, self.follower.leg.phase)
