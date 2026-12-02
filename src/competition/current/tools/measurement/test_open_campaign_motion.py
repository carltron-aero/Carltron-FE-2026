import json
import math
import multiprocessing as mp
from concurrent.futures import Future
from dataclasses import replace
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from plan_open_campaign import ROOT, SECTIONS, checked_leg, island, plan_return, predicted_finish, rotate_pose
from open_campaign_motion import OpenCampaignMotion, TransferFollower, body_blocked, recovery_start_hint, unobstructed_beams
from run_open_shakedown import (WIDTHS, audit, resume_shakedown, runtime_command, shakedown,
                                speed_evidence, start_from_staging, start_from_transfer_stop)
from robot_core import navigation_global as navigation
from robot_core.command_authority import AuthorityChannel, Evaluator, PhysicalStartPermission
from robot_core.international_rules import MaintainedEnable
from robot_core.motion_process import CompetitionMotion, LatestPacket, MemoryOutputs, MotionView, measurement_imports
from robot_core.perception import Pose, RobotPerception, ScanSnapshot, SharedTelemetry, parse_args, parking_x_bounds

measurement_imports()

def body_state(actual, side, now, speed=0., yaw=0.):
    x, y, heading = rotate_pose(actual, -side % 4)
    return SimpleNamespace(x=x-1.5, y=y-1.5, h=math.degrees(heading), t=now, map_age_s=.075,
                           vx=math.cos(heading)*speed, vy=math.sin(heading)*speed, vh=math.degrees(yaw))


def fixture_layout(case, now):
    return dict(source_t=now-.09, sections={s: dict(classification='close' if g == .6 else 'far', caution=False)
                   for s,g in zip(SECTIONS, case['relative_widths_m'], strict=True)})


class CampaignMotionTests(unittest.TestCase):
    def test_speed_feedback_bridges_until_local_raw_history_recovers(self):
        motion = MotionView.__new__(MotionView)
        snap = dict(last_source=1.1, translation_quality=dict(
            state='healthy', translation_used=True, map_backed_translation=True))
        estimator = SimpleNamespace(snapshot=snap, error=None,
                                    history=SimpleNamespace(points=[], fault_t=1.0))
        motion.competition_estimator = estimator
        raw = SimpleNamespace(otos_status_raw=0)
        pose = SimpleNamespace(map_age_s=.09, vx=1.35, vy=0.)
        estimator.sample = lambda *_: pose
        self.assertIs(motion.drive_feedback_pose(raw), pose)
        self.assertEqual(pose.speed_source, 'fused_forward')
        pose.map_age_s = .20
        self.assertIsNone(motion.drive_feedback_pose(raw))
        pose.map_age_s = .09
        estimator.history.fault_t = 1.2
        self.assertIsNone(motion.drive_feedback_pose(raw))

    def test_stationary_inside_start_can_be_past_the_earliest_tangent(self):
        command = runtime_command(Path('example'), Path('example/campaign.json'), False,
                                  inward_route=True, corner_radius=.55, outline_commit=.07)
        with patch('sys.platform', 'linux'):
            args = parse_args(command[3:])
        args.free_race = True
        args.navigation_direction = 'CLOCK'
        case = shakedown(20261129, 1, start_case='top-clock-inner-1')['cases'][0]
        pose = body_state(case['rear_axle_pose_m_rad'], case['side_index'], 1.)
        route = navigation.project_pose_for_navigation(pose, args)
        args.free_race_inner_config = dict(measured_turn_schedule=True, **fixture_layout(case, 1.))
        args.free_race_inner_config['stationary'] = args.free_race_inner_config['sections']
        self.addCleanup(navigation.reset_competition_navigation)
        for progress, lateral_lane in ((0., 'inner_tight'), (.05, 'outer_pass')):
            navigation.reset_competition_navigation()
            navigation._update_route_progress(route)
            navigation._HYBRID_STATE.route_progress_m = progress
            navigation._update_open_turn(route, pose, args)
            applied = navigation._HYBRID_STATE.free_race_lane_plan_applied
            self.assertEqual(applied['bottom']['lane_name'], lateral_lane)

    def test_outer_transfer_predicts_the_measured_brake_steering_response(self):
        target = shakedown(20261129, 1, start_case='bottom-counter-middle-2')['cases'][0]
        start = (1.44475, 2.68414, 3.09213)
        observed = (.30375, .83456, -1.44386)
        leg, = plan_return(start, 'COUNTER', target, WIDTHS)
        self.assertTrue(leg.race_outer_profile)
        self.assertEqual(leg.speed_mps, .70)
        for prototype, expected in ((replace(leg, race_outer_profile=False), 'wall_stopping_margin'), (leg, 'ok')):
            follower = TransferFollower(prototype, island(WIDTHS))
            follower.index = int(np.argmin(np.linalg.norm(follower.path[:, :2]-observed[:2], axis=1)))
            reason, _, _ = follower.command(observed, .680, np.empty((0, 2)),
                                             yaw_rate=math.radians(65.5), signed_speed=.680)
            self.assertEqual(reason, expected)

    def test_angled_north_finish_can_rejoin_the_perimeter_for_a_west_start(self):
        finish = (1.636090, 2.355985, -2.547622)
        target = shakedown(20261129, 1, start_case='left-counter-middle-2')['cases'][0]
        reverse, forward = plan_return(finish, 'COUNTER', target, WIDTHS)
        self.assertEqual((reverse.phase, reverse.travel), ('reverse_corner_alignment', -1))
        self.assertEqual((forward.phase, forward.travel), ('forward_return', 1))
        self.assertEqual(reverse.points[-1], forward.points[0])
        self.assertEqual(forward.points[-1], tuple(target['rear_axle_pose_m_rad']))
        self.assertGreater(min(reverse.minimum_gap_m, forward.minimum_gap_m), .055)

    def test_orderly_owner_shutdown_allows_slow_cleanup_and_emergency_still_forces_exit(self):
        with patch('robot_core.hw_pwm.coast') as coast:
            for unhealthy in (False, True):
                joins = []
                process = SimpleNamespace(exitcode=None)

                def join(timeout=None):
                    joins.append(timeout)
                    if timeout is not None and timeout >= 1.4:
                        process.exitcode = 0

                def kill():
                    process.exitcode = -9

                process.join = join
                process.is_alive = lambda: process.exitcode is None
                process.kill = kill
                motion = SimpleNamespace(process=process, inline=False, args=SimpleNamespace(enable_drive_control=True))
                exitcode, timed_out, _ = CompetitionMotion._join_motion_owner(motion, unhealthy)
                self.assertEqual((exitcode, timed_out), (-9, True) if unhealthy else (0, False))
                self.assertEqual(joins, [.10, None] if unhealthy else [3.])
            coast.assert_called_once_with()

    def test_launch_profile_uses_real_motion_path_with_physical_gate(self):
        command = runtime_command(Path('example'), Path('example/campaign.json'), False)
        with patch('sys.platform', 'linux'):
            args = parse_args(command[3:])
        self.assertFalse(args.enable_drive_control)
        self.assertTrue(args.motion_process and args.native_map_clock and args.direct_lidar)
        self.assertTrue(args.competition_start_gate and args.free_race_native_discovery)
        self.assertEqual(args.deadman_source, 'physical')
        self.assertEqual(args.drive_command_max_speed_mps, 1.20)
        self.assertEqual(args.competition_start_delay_s, .60)

    def test_official_launcher_keeps_autonomous_start_without_campaign_inputs(self):
        command = runtime_command(Path('example'), None, True)
        measured = runtime_command(Path('example'), Path('example/campaign.json'), True,
                                   verify_speed=True, inward_route=True)
        with patch('sys.platform', 'linux'):
            args = parse_args(command[3:])
            measured_args = parse_args(measured[3:])
        self.assertTrue(args.official_run and args.enable_drive_control and args.free_race_native_discovery)
        self.assertIsNone(args.lab_open_campaign)
        self.assertEqual((args.race_mode, args.navigation_direction), ('auto', 'auto'))
        self.assertEqual((args.competition_start_delay_s, args.competition_initial_stationary_s), (.60, 0.))
        self.assertEqual(args.deadman_source, 'physical')
        self.assertFalse(args.external_optical_url)
        for field in ('free_race_speed_mps', 'drive_command_max_speed_mps', 'free_race_lookahead_m',
                      'free_race_outer_lane_m', 'free_race_layout_inside_lane_m', 'free_race_layout_corner_radius_m',
                      'drivebase_current_forward_limit_mps', 'drivebase_target_model_max_duty',
                      'drivebase_target_model_duty_margin'):
            with self.subTest(field=field):
                self.assertEqual(getattr(args, field), getattr(measured_args, field))
        self.assertEqual(args.drivebase_current_forward_limit_mps, 1.20)
        self.assertEqual(args.drivebase_target_model_max_duty, .66)

    def test_open_release_uses_the_measured_profile_at_the_physical_start(self):
        official = runtime_command(Path('example'), None, True, open_release_profile=True)
        measured = runtime_command(Path('example'), Path('example/campaign.json'), True,
                                   verify_speed=True, verification_duty=.76, inward_route=True,
                                   corner_radius=.55, outline_commit=.07, trial_speed=1.40,
                                   exit_lead_ms=15., otos_recovery_trial=True, negative_trim_limit=.10)
        with patch('sys.platform', 'linux'):
            args = parse_args(official[3:])
            baseline = parse_args(measured[3:])
        for name in ('free_race_speed_mps', 'drive_command_max_speed_mps', 'free_race_lookahead_m',
                     'free_race_outer_lane_m', 'free_race_layout_inside_lane_m',
                     'free_race_layout_corner_radius_m', 'free_race_outline_commit_offset_m',
                     'free_race_exit_lead_ms', 'navigation_fixed_route_recovery_connector',
                     'drivebase_current_forward_limit_mps', 'drivebase_target_model_max_duty',
                     'drivebase_target_model_duty_margin', 'drivebase_target_model_negative_trim_limit'):
            with self.subTest(name=name):
                self.assertEqual(getattr(args, name), getattr(baseline, name))
        self.assertTrue(args.official_run and args.open_release_profile and args.competition_start_gate)
        self.assertEqual((args.race_mode, args.navigation_direction, args.deadman_source), ('auto', 'auto', 'physical'))
        self.assertEqual(args.competition_start_delay_s, .60)
        self.assertIsNone(args.lab_open_campaign)
        self.assertFalse(args.external_optical_url or args.lab_maintained_enable or args.lab_open_corner_speed_feedback)
        with patch('sys.platform', 'linux'), patch('sys.stderr'), self.assertRaises(SystemExit):
            parse_args(['--open-release-profile', '--lab-open-campaign', 'test.json'])

    def test_open_only_qualification_brakes_when_startup_detects_obstacle(self):
        pose = Pose()
        initial = dict(status='locked', race_mode='obstacle', navigation_direction='CLOCK')
        shared = Mock()
        shared.snapshot.return_value = pose, None, None, 1, 'startup_classifier_parking', initial, {}
        perception = SimpleNamespace(args=SimpleNamespace(open_release_profile=True), shared=shared,
                                     _prior_control_start_t=0., competition_estimator=None,
                                     _competition_state=lambda now: {'drive_logic_allowed': True},
                                     _refresh_control_runtime_payload=Mock())
        RobotPerception.update_control_preview(perception)
        shared.update_competition_wait_command.assert_called_once()
        command = shared.update_competition_wait_command.call_args
        self.assertEqual(command.args[0], 'open_qualification_requires_open_mode')
        self.assertTrue(command.kwargs['brake'])

    def test_lab_switch_requires_two_on_samples_and_revokes_on_off_or_missing(self):
        command = runtime_command(Path('example'), Path('example/campaign.json'), True, maintained_enable=True)
        with patch('sys.platform', 'linux'):
            args = parse_args(command[3:])
        self.assertTrue(args.lab_maintained_enable)
        self.assertEqual(args.competition_start_delay_s, .60)
        for off in (False, None):
            enable = MaintainedEnable()
            self.assertFalse(enable.observe(True))
            self.assertFalse(enable.observe(off))
            self.assertFalse(enable.revoked)
            self.assertFalse(enable.observe(True))
            self.assertTrue(enable.observe(True))
            self.assertFalse(enable.observe(off))
            self.assertTrue(enable.revoked)
            self.assertFalse(enable.observe(True))
            self.assertFalse(enable.observe(True))
        with patch('sys.platform', 'linux'), patch('sys.stderr'), self.assertRaises(SystemExit):
            parse_args(['--official-run', '--lab-maintained-enable'])

    def test_physical_permission_contention_never_grants_or_extends_a_lease(self):
        permission = PhysicalStartPermission(mp.get_context('spawn'))
        lock = permission.until.get_lock()
        with lock:
            self.assertEqual(permission.deadline(), 0.)
        permission.publish(100.06)
        self.assertEqual(permission.deadline(), 100.06)
        with lock:
            permission.until.get_obj().value = 0.
            self.assertEqual(permission.deadline(), 100.06)
        self.assertEqual(permission.deadline(), 0.)

    def test_speed_qualification_exercises_the_motor_limit_and_requires_sustained_speed(self):
        from robot_core.parking_control import LaneApproachControl
        with patch('sys.platform', 'linux'):
            command = runtime_command(Path('run'), Path('campaign.json'), True, verify_speed=True)
            args = parse_args(command[3:])
        self.assertEqual(args.drivebase_current_forward_limit_mps, 1.20)
        controller = LaneApproachControl(.94, 0., args.drivebase_current_forward_limit_mps)
        for _ in range(50):
            target, duty = controller.update(1.20, 1.04, .01, .3, 'target-model',
                duty_ceiling=args.drivebase_target_model_max_duty, duty_margin=args.drivebase_target_model_duty_margin)
        self.assertAlmostEqual(target, 1.20)
        self.assertGreater(duty, .60)
        with patch('sys.platform', 'linux'):
            extended = runtime_command(Path('run'), Path('campaign.json'), True,
                                       verify_speed=True, verification_duty=.70)
            extended = parse_args(extended[3:])
        self.assertEqual(extended.drivebase_current_forward_limit_mps, 1.20)
        self.assertAlmostEqual(extended.drivebase_target_model_max_duty, .70)
        samples = [dict(received_t=i*.01, velocity_mps_dps=(.95,0.,0.), admitted_to_control=True) for i in range(101)]
        self.assertFalse(speed_evidence(samples, 0., 1.)['speed_verified'])
        for sample in samples[20:64]:
            sample['velocity_mps_dps'] = (1.19,0.,0.)
        self.assertTrue(speed_evidence(samples, 0., 1.)['speed_verified'])
        samples[41]['admitted_to_control'] = False
        self.assertFalse(speed_evidence(samples, 0., 1.)['speed_verified'])

    def test_high_speed_profile_can_learn_lower_steady_duty_on_a_fresh_pack(self):
        from robot_core.parking_control import LaneApproachControl

        with patch('sys.platform', 'linux'):
            command = runtime_command(Path('run'), Path('campaign.json'), True,
                                      verify_speed=True, verification_duty=.76, trial_speed=1.40,
                                      inward_route=True, corner_radius=.55, outline_commit=.07,
                                      negative_trim_limit=.10)
            profile = parse_args(command[3:])
        self.assertEqual(profile.drivebase_target_model_negative_trim_limit, .10)
        outcomes = []
        for negative_trim_limit in (.05, profile.drivebase_target_model_negative_trim_limit):
            speed, progress = 1.44, 0.
            regulator = LaneApproachControl(speed, progress, 1.40)
            for _ in range(1600):
                target, duty = regulator.update(1.40, speed, .01, progress, 'target-model',
                                               duty_ceiling=.76, duty_margin=.08,
                                               negative_trim_limit=negative_trim_limit)
                self.assertLessEqual(duty, .76)
                # The fresh-pack trace stays near 1.44 m/s at about 67% duty.
                speed += .01/.15*(1.44+2.*(duty-.67)-speed)
                progress += speed*.01
            outcomes.append(speed)
            self.assertAlmostEqual(target, 1.40)
        self.assertGreater(outcomes[0], 1.43)
        self.assertAlmostEqual(outcomes[1], 1.40, delta=.005)

    def test_corner_speed_trial_keeps_the_cap_and_bounds_the_feedback_change(self):
        from robot_core.motion_process import corner_forward_speed

        with patch('sys.platform', 'linux'):
            command = runtime_command(Path('run'), Path('campaign.json'), True,
                                      verify_speed=True, verification_duty=.76, trial_speed=1.40,
                                      inward_route=True, corner_radius=.55, outline_commit=.07,
                                      negative_trim_limit=.10, corner_speed_tune=True)
            profile = parse_args(command[3:])
        self.assertTrue(profile.lab_open_corner_speed_feedback)
        self.assertEqual(profile.drive_command_max_speed_mps, 1.40)
        self.assertEqual(profile.drive_command_steering_speed_min_mps, 1.40)
        self.assertEqual(corner_forward_speed(1.45, 1.35, 0.), 1.45)
        self.assertAlmostEqual(corner_forward_speed(1.45, 1.35, 75.), 1.4225)
        self.assertAlmostEqual(corner_forward_speed(1.45, 1.35, -105.), 1.395)
        self.assertEqual(corner_forward_speed(1.4, float("nan"), 110.), 1.4)

    def test_inside_finish_can_return_directly_to_the_outer_box(self):
        case, = shakedown(20261129, 1, start_case='top-clock-outer-1')['cases']
        for start in ((1.353, 2.313, -.075), (1.358, 2.305, -.071)):
            legs = plan_return(start, 'CLOCK', case, WIDTHS)
            self.assertEqual([leg.phase for leg in legs], ['reverse_alignment', 'forward_landing'])
            self.assertLess(sum(leg.distance_m for leg in legs), 1.65)
            self.assertGreater(min(leg.minimum_gap_m for leg in legs), .19)

    def test_native_open_worker_starts_before_receiving_stationary_sweeps(self):
        from robot_core.open_discovery_process import NativeOpenWorker
        native = NativeOpenWorker()
        try:
            self.assertTrue(native.booted.wait(8.))
            self.assertIsNone(native.snapshot())
            angles = np.linspace(-math.pi, math.pi, 2160)
            xy = np.column_stack((np.cos(angles), np.sin(angles))).tobytes()
            native.seed([0.]*8, Pose(), [(10.+.06*i, xy) for i in range(4)])
            until = time.monotonic()+5.
            while native.snapshot() is None and time.monotonic() < until:
                time.sleep(.01)
            snapshot = native.snapshot()
            self.assertIsNotNone(snapshot)
            self.assertTrue(snapshot['ready'])
            self.assertEqual(set(snapshot['sections']), set(SECTIONS))
        finally:
            self.assertEqual(native.close()['exitcode'], 0)

    def test_real_authority_and_motion_view_accept_signed_controls_then_veto(self):
        args = parse_args(['--no-drive-control'])
        args.lab_open_campaign = Path('example.json')
        async_channel = LatestPacket(mp.get_context('spawn'), 262144)
        channel = AuthorityChannel('process', Path('unused.json'), field=True, direct=True, poll=True, physical_start=True)
        user = SimpleNamespace(shared=SharedTelemetry(360, Pose(), 1.0, .32), args=args)
        channel.attach_direct(user)
        authority = Evaluator(args, channel)
        motion = MotionView(args, async_channel)
        motion.direct_authority = channel
        pose = SimpleNamespace(otos_travel_mode='', map_age_s=.09)
        motion.competition_estimator.sample = lambda *a, **kw: pose
        now = time.monotonic()
        channel.physical_permission.publish(now+2.)
        channel.publish_otos(Pose(t=now))
        OpenCampaignMotion.publish_transfer(user, now, now-.06, -.16, -2.)
        self.assertTrue(async_channel.put(authority.frame()))
        cmd = motion.drive_command_for_actuation()
        self.assertTrue(cmd['actuation_allowed'], cmd)
        self.assertEqual(cmd['target_speed_mps'], -.16)
        self.assertTrue(cmd['allow_reverse'])
        pose.map_age_s = .21
        self.assertEqual(motion.drive_command_for_actuation()['reason'], 'open_transfer_map_expired')
        pose.map_age_s = .09

        OpenCampaignMotion.publish_transfer(user, now, now-.18, -.16, -2.)
        self.assertTrue(async_channel.put(authority.frame()))
        self.assertEqual(motion.drive_command_for_actuation()['reason'], 'open_transfer_lidar_expired')
        channel.physical_permission.publish(0.)
        self.assertEqual(motion.drive_command_for_actuation()['reason'], 'physical_start_permission')
        channel.close()

    def test_production_drive_controller_brakes_at_transfer_lease_loss_with_memory_outputs(self):
        from importlib import import_module
        import sys
        sys.path.insert(0, str(ROOT/'src/tests'))
        from competition_parking_simulation import simulated_adapter_modules
        with patch.dict(sys.modules, simulated_adapter_modules()):
            from perception_web_test import DriveControlThread
            drivebase = import_module('robot_core.drivebase')

        args = parse_args(['--no-drive-control', '--no-led-status', '--drive-debug-log', ''])
        args.lab_open_campaign = Path('example.json')
        mailbox = LatestPacket(mp.get_context('spawn'), 262144)
        channel = AuthorityChannel('process', Path('unused.json'), field=True, direct=True, poll=True, physical_start=True)
        publisher = SimpleNamespace(shared=SharedTelemetry(360, Pose(), 1., .32), args=args)
        channel.attach_direct(publisher)
        authority = Evaluator(args, channel)
        view = MotionView(args, mailbox)
        view.direct_authority = channel
        view.competition_estimator.sample = lambda *a, **kw: SimpleNamespace(otos_travel_mode='', map_age_s=.09)
        drive = DriveControlThread(args, view)
        drive.simulated_io = MemoryOutputs()
        with patch.dict(sys.modules, {'robot_core.drivebase': drivebase}):
            self._exercise_drive_thread(drive, publisher, channel, authority, mailbox)

    def _exercise_drive_thread(self, drive, publisher, channel, authority, mailbox):
        drive.thread.start()
        try:
            saw_velocity = False
            deadline = time.monotonic()+1.8
            while time.monotonic() < deadline and drive.thread.is_alive():
                now = time.monotonic()
                channel.physical_permission.publish(now+.40)
                channel.publish_otos(Pose(t=now))
                OpenCampaignMotion.publish_transfer(publisher, now, now-.03, -.16, -2.)
                frame = authority.frame()
                if frame is not None:
                    mailbox.put(frame)
                if drive.last_output_kind == 'velocity':
                    saw_velocity = True
                    break
                time.sleep(.007)
            self.assertTrue(saw_velocity)
            deadline = time.monotonic()+.45
            while time.monotonic() < deadline and drive.last_output_kind != 'brake':
                time.sleep(.008)
            self.assertEqual(drive.last_output_kind, 'brake')
            self.assertEqual(drive.telemetry_command[2]['reason'], 'mission_command_expired')
        finally:
            drive.stop()
            channel.close()

    def test_each_shakedown_pose_has_a_blind_stationary_start(self):
        from robot_core import open_layout
        from robot_core.international_start import classify_stable_start
        from robot_core.open_wall_geometry import island_bounds

        args = parse_args(['--free-race-lookahead-layout'])
        bearings = np.radians(np.linspace(-173., 173., 1000))
        local = np.column_stack((np.cos(bearings), np.sin(bearings)))
        for case in shakedown(20261129, 6)['cases']:
            x, y, h = rotate_pose(case['rear_axle_pose_m_rad'], -case['side_index'] % 4)
            origin = np.broadcast_to([x+args.lidar_offset_x*math.cos(h), y+args.lidar_offset_x*math.sin(h)], local.shape)
            ray = np.column_stack((np.cos(bearings+h), np.sin(bearings+h)))
            low, high = island_bounds(np.asarray(case['relative_widths_m']))
            inner, inc = open_layout.first_island_hit(origin, ray, low, high)
            outer, oi = open_layout.outer_hit(origin, ray)
            valid = np.where(inner < outer, inc, oi) >= math.sin(math.radians(20.))
            points = (np.minimum(inner, outer)[:, None]*local)[valid]
            start = classify_stable_start([points]*5, args, *parking_x_bounds(args))
            self.assertIsNotNone(start, case['id'])
            self.assertEqual((start['mode'], start['direction']), ('free', case['direction']))

    def test_active_transfer_range_blocking_and_stale_scan(self):
        points = np.array([[1.02, .49], [1.03, .50], [1.04, .51]])
        self.assertTrue(body_blocked(points, [(1., .50, math.pi)]))
        self.assertFalse(body_blocked(points, [(1., .35, math.pi)]))
        campaign = OpenCampaignMotion(shakedown(41, 1), Path('unused.jsonl'))
        self.addCleanup(campaign.close)
        self.assertIsNone(campaign._scan(None, None, SimpleNamespace(t=1., end_t=1.03, reference_local_pose=None), 1.31))

    def test_straight_landing_steers_toward_terminal_heading_before_braking(self):
        bounds = island(WIDTHS)
        points = tuple((x, 2.48, 0.) for x in np.linspace(1.5, 1.77, 61))
        follower = TransferFollower(checked_leg('forward_landing', 1, points, bounds, .20), bounds)
        reason, speed, turn = follower.command((1.68, 2.470, math.radians(7.1)), .16, np.empty((0, 2)))
        self.assertEqual(reason, 'ok')
        self.assertGreater(speed, 0.)
        self.assertLess(turn, -.8)

    def test_replanned_landing_starts_forward_from_an_aligned_reverse_stop(self):
        spec = shakedown(20261129, 2)
        target = spec['cases'][1]
        start = (1.2844, 2.4887, -.0007)
        steps = plan_return(start, 'CLOCK', target, WIDTHS)
        self.assertEqual([leg.phase for leg in steps], ['forward_landing'])
        self.assertEqual(steps[0].travel, 1)
        self.assertLess(steps[0].speed_mps, .21)
        self.assertGreater(steps[0].minimum_gap_m, .40)

    def test_checked_landing_connector_applies_heading_control_with_nonzero_exit_curvature(self):
        spec = shakedown(20261129, 2)
        target = spec['cases'][1]
        start = (1.2818884, 2.4908931, -.000897)
        leg, = plan_return(start, 'CLOCK', target, WIDTHS)
        follower = TransferFollower(leg, island(WIDTHS))
        self.assertGreater(abs(follower.exit_curvature), .03)
        follower.index = len(follower.path)-15
        reason, _, curvature = follower.command((1.71, 2.474, math.radians(6.)), .14, np.empty((0,2)))
        self.assertEqual(reason, 'ok')
        self.assertLess(curvature, -.5)

    def test_transfer_rebases_deskewed_points_and_rejects_undeskewed_motion(self):
        campaign = OpenCampaignMotion(shakedown(41, 1), Path('unused.jsonl'))
        self.addCleanup(campaign.close)
        campaign.frame_side = 1
        pose = Pose(t=1.1, x=.6, y=.3, h=90., vy=.30)
        shared = SimpleNamespace(pose_at=lambda t: Pose(t=t, x=.1))
        perception = SimpleNamespace(shared=shared, args=parse_args(['--no-drive-control']))
        # The old heading was 0°. The new accepted anchor turns the sweep 90°,
        # and the physical side transform counter-rotates it by the same angle.
        local = np.column_stack((np.linspace(.3, .5, 45), np.linspace(-.12, .12, 45)))
        old_pose = Pose(t=1., x=-.2, y=.4)
        scan = ScanSnapshot(t=1., end_t=1.03, points_lidar=np.vstack((np.zeros_like(local), [[np.nan, 0.]])),
                            points_field=np.vstack((local+[-.2,.4], [[np.nan, 0.]])),
                            reference_pose=old_pose, reference_local_pose=Pose(t=1.), deskewed=True)
        np.testing.assert_allclose(campaign._scan(perception, pose, scan, 1.12), local+[1.70,.90])
        scan.end_t = 1.02
        self.assertIsNone(campaign._scan(perception, pose, scan, 1.12))
        scan.end_t = 1.04
        scan.deskewed = False
        self.assertIsNone(campaign._scan(perception, pose, scan, 1.12))
        scan.deskewed = True
        scan.points_field = scan.points_field[:39]
        self.assertIsNone(campaign._scan(perception, pose, scan, 1.12))
        scan.points_field = local+[-.2,.4]
        scan.points_lidar = np.zeros_like(local)
        scan.end_t = 1.15
        scan.received_t = 1.117
        np.testing.assert_allclose(campaign._scan(perception, pose, scan, 1.12), local+[1.70,.90])
        self.assertEqual(campaign.scan_stamp, scan.received_t)
        self.assertIsNone(campaign._scan(perception, pose, scan, 1.29))

    def test_only_physically_shadowed_rear_beams_are_excluded_from_transfer(self):
        angles = np.radians([-178.3, -177.5, -176.8, 0., 176.9, 179.7])
        points = np.column_stack((np.cos(angles), np.sin(angles)))
        np.testing.assert_array_equal(unobstructed_beams(points), [False, False, True, True, True, False])

    def test_swept_body_uses_padded_nose_contour_at_the_recorded_landing(self):
        pose = (1.406504, .463797, 2.971940)
        recorded = np.asarray([[1.224750,.575794], [1.218090,.576054],
                               [1.216523,.575212], [1.213177,.575266]])
        self.assertFalse(body_blocked(recorded, [pose]))
        rear_axle = np.array(pose[:2])
        forward = np.array([math.cos(pose[2]), math.sin(pose[2])])
        near_nose = np.array([rear_axle+d*forward for d in (.194, .199, .206)])
        self.assertTrue(body_blocked(near_nose, [pose]))

    def test_race_finish_can_use_checked_local_return(self):
        target = shakedown(20261129, 1)['cases'][0]
        start = (1.64649, .28240, 2.86328)
        reverse, landing = plan_return(start, 'CLOCK', target, WIDTHS)
        self.assertEqual((reverse.phase, landing.phase), ('reverse_alignment', 'forward_landing'))
        self.assertLess(reverse.distance_m + landing.distance_m, 2.)
        self.assertEqual((reverse.speed_mps, landing.speed_mps), (.20, .20))
        np.testing.assert_allclose(landing.points[-1], target['rear_axle_pose_m_rad'])

    def test_angled_north_finish_can_reverse_to_a_checked_landing(self):
        case = shakedown(20261129, 1, start_case='top-counter-outer-2')['cases'][0]
        finish = (1.59563, 2.34673, -2.18753)
        reverse, landing = plan_return(finish, case['direction'], case, WIDTHS)
        self.assertEqual((reverse.phase, reverse.travel, reverse.speed_mps), ('reverse_corner_alignment', -1, .12))
        self.assertEqual(reverse.points[-1], landing.points[0])
        self.assertGreater(min(reverse.minimum_gap_m, landing.minimum_gap_m), .16)
        np.testing.assert_allclose(landing.points[-1], case['rear_axle_pose_m_rad'])

    def test_long_return_retains_slow_connector_and_landing(self):
        target = shakedown(20261129, 1)['cases'][0]
        bounds = island(WIDTHS)
        # A larger heading mismatch requires the normal forward loop.
        leg, = plan_return((1.64649, .28240, 2.825), 'CLOCK', target, WIDTHS)
        self.assertGreater(leg.distance_m, 9.)
        self.assertEqual(leg.speed_mps, .70)
        self.assertFalse(leg.race_outer_profile)
        follower = TransferFollower(leg, bounds)
        for station, speed in ((.6, .30), (4., .55), (leg.distance_m-.15, .20)):
            follower.index = int(np.searchsorted(follower.s, station))
            pose = follower.path[follower.index]
            reason, target_speed, _ = follower.command(pose, .15, np.empty((0, 2)))
            self.assertEqual(reason, 'ok')
            self.assertGreater(target_speed, 0.)
            self.assertLessEqual(target_speed, speed + 1e-6)
            if station == 4.:
                self.assertAlmostEqual(target_speed, .55)

    def test_return_limits_speed_for_an_obstruction_beyond_the_braking_tail(self):
        start = (1.4, .23, 0.)
        bounds = island(WIDTHS)
        path = tuple((start[0]+i*.008, start[1], start[2]) for i in range(50))
        leg = checked_leg('forward_landing', 1, path, bounds, .45)
        obstacle = np.asarray([[1.69,.23], [1.69,.228], [1.69,.232]])
        follower = TransferFollower(leg, bounds)
        reason, speed, _ = follower.command(start, .12, obstacle, signed_speed=.12)
        self.assertEqual(reason, 'ok')
        self.assertGreater(speed, .12)
        self.assertLess(speed, .30)
        self.assertEqual(follower.command(start, .40, obstacle, signed_speed=.40)[0], 'range_obstruction')

    def test_transfer_waits_for_applied_brake_and_rest_before_resuming(self):
        spec = shakedown(41, 2)
        first, target = spec['cases']
        shared = SharedTelemetry(360, Pose(), 1., .32)
        shared.drivebase_brake_since = lambda t: None
        perception = SimpleNamespace(shared=shared, args=parse_args(['--no-drive-control']))
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            campaign = OpenCampaignMotion(spec, Path(tmp)/'events.jsonl')
            self.addCleanup(campaign.close)
            x, y, h = actual = predicted_finish(first)
            campaign.follower = TransferFollower(plan_return(actual, first['direction'], target, WIDTHS)[0],
                                                 campaign.bounds)
            campaign.phase = 'transfer'
            obstacle = [(x+.09*math.cos(h), y+.09*math.sin(h))]*3

            def step(now, points, speed=0., stamp=None):
                campaign._scan = lambda *a: points
                campaign.scan_stamp = now if stamp is None else stamp
                pose = body_state(actual, campaign.frame_side, now, speed)
                return campaign.before_plan(perception, pose, {}, None, now, {})

            clear = np.empty((0,2))
            self.assertFalse(step(9.9, clear)['brake'])
            self.assertTrue(step(10., None, .10)['brake'])
            self.assertTrue(step(10.1, clear)['brake'])
            shared.drivebase_brake_since = lambda t: 10.2
            for t, points in ((10.4, clear), (10.44, None), (10.48, clear), (10.52, None)):
                self.assertTrue(step(t, points)['brake'])
            self.assertTrue(step(10.56, clear)['brake'])
            self.assertTrue(step(10.60, clear, stamp=10.56)['brake'])
            self.assertTrue(step(10.62, np.asarray(obstacle))['brake'])
            self.assertTrue(step(10.68, clear)['brake'])
            self.assertTrue(step(10.72, clear)['brake'])
            self.assertFalse(campaign.done)
            self.assertFalse(step(10.76, clear)['brake'])
            self.assertTrue(step(10.80, np.asarray(obstacle))['brake'])
            self.assertEqual(campaign.failure, 'range_obstruction')

    def test_audit_fails_on_a_recording_hole_or_a_repeated_trial(self):
        spec = shakedown(41, 2)
        first, second = [case['id'] for case in spec['cases']]
        events = [dict(t=t, kind=kind, case=case) for t,kind,case in (
            (1.,'trial_started',first), (1.8,'trial_finished',first), (2.1,'trial_started',second),
            (2.8,'trial_finished',second), (3.,'campaign_finished',None))]
        streams = {name: [dict(received_t=.8+i*dt) for i in range(round(2.4/dt))]
                   for name,dt in [('otos', .007), ('lidar_ros', .067)]}
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            out = Path(folder)
            event_file = out/'campaign-events.jsonl'
            event_file.write_text('\n'.join(map(json.dumps, events)), encoding='utf-8')
            (out/'motion-owner.json').write_text('{"sensor_drops":0}', encoding='utf-8')
            with patch('run_open_shakedown.load_capture', return_value=(streams, 0)):
                self.assertTrue(audit(out, spec)['complete'])
                events[3]['case'] = first
                event_file.write_text('\n'.join(map(json.dumps, events)), encoding='utf-8')
                self.assertFalse(audit(out, spec)['complete'])
                events[3]['case'] = second
                event_file.write_text('\n'.join(map(json.dumps, events)), encoding='utf-8')
                streams['lidar_ros'] = [row for row in streams['lidar_ros'] if not 1.65 < row['received_t'] < 2.05]
                result = audit(out, spec)
                self.assertFalse(result['capture_verified'])
                self.assertGreater(result['recording']['lidar_ros']['active_max_gap_ms'], 300.)
                event_file.write_text(event_file.read_text(encoding='utf-8')+'\n{', encoding='utf-8')
                self.assertIn('events_error', audit(out, spec))

    def test_six_run_audit_excludes_interrupted_campaigns_and_unplanned_brakes(self):
        spec = dict(shakedown(41, 6), verify_speed=True)
        cases = [case['id'] for case in spec['cases']]
        rows = []
        for i, case in enumerate(cases):
            start = 1.+i*2.
            rows.extend((dict(t=start, kind='trial_started', case=case),
                         dict(t=start+1., kind='trial_finished', case=case,
                              race_timing={'full_gate_pass_count': 3})))
        rows.append(dict(t=12.5, kind='campaign_finished'))
        streams = {name: [dict(received_t=i*dt, velocity_mps_dps=(1.20, 0., 0.), admitted_to_control=True)
                          for i in range(round(13./dt))] for name, dt in [('otos', .007), ('lidar_ros', .067)]}
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            out = Path(folder)
            ledger = out/'campaign-events.jsonl'
            ledger.write_text('\n'.join(map(json.dumps, rows)), encoding='utf-8')
            (out/'motion-owner.json').write_text('{"sensor_drops":0,"trace_drops":0,"simulated_outputs":false}',
                                                encoding='utf-8')
            trace = out/'drive_commands.csv'
            header = ('t,actuation_allowed,motion_applied_duty,motion_applied_mode,reason,target_mps,'
                      'mission_lease_remaining_ms,steering_tracking_map_age_s\n')
            normal = [line for i in range(len(cases)) for line in (
                      *(f'{1.05+2.*i+.05*tick},1,.34,drive,ok,1.20,30,.09\n' for tick in range(18)),
                      f'{1.95+2.*i},0,0,brake,free_race_finish_stop,0.,30,.09\n')]
            trace.write_text(header+''.join(normal), encoding='utf-8')
            with patch('run_open_shakedown.load_capture', return_value=(streams, 0)):
                self.assertTrue(audit(out, spec, runtime_status=0)['six_run_onboard_verified'])
                self.assertFalse(audit(out, spec, runtime_status=1)['six_run_onboard_verified'])
                trace.write_text(header+''.join((*normal[:4], *normal[5:])), encoding='utf-8')
                self.assertFalse(audit(out, spec, runtime_status=0)['six_run_onboard_verified'])
                interrupted = normal.copy()
                interrupted[23] = '3.25,0,0,brake,transfer_hold,0.0,29,.10\n'
                trace.write_text(header+''.join(interrupted), encoding='utf-8')
                self.assertFalse(audit(out, spec, runtime_status=0)['six_run_onboard_verified'])
                resumed = dict(spec, resume={'completed': cases[:4], 'previous': 'interrupted'})
                resumed_rows = [dict(t=8.5, kind='transfer_resumed'), *rows[8:]]
                ledger.write_text('\n'.join(map(json.dumps, resumed_rows)), encoding='utf-8')
                receipt = audit(out, resumed, runtime_status=0)
                self.assertTrue(receipt['complete'])
                self.assertFalse(receipt['six_run_onboard_verified'])

    def test_staging_entry_checks_parked_capture_and_all_six_have_checked_transfers(self):
        spec = shakedown(20261129, 6)
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            out = Path(folder)
            parked = [1.508468, .238722, -3.139399]
            (out/'campaign.json').write_text(json.dumps(spec), encoding='utf-8')
            (out/'summary.json').write_text(json.dumps(dict(recording_drops=0, motion_sensor_drops=0)), encoding='utf-8')
            (out/'campaign-events.jsonl').write_text(json.dumps(dict(kind='campaign_finished', pose=parked)), encoding='utf-8')
            trace = out/'drive_commands.csv'
            trace.write_text('motion_applied_mode,actuation_allowed\nbrake,0\n', encoding='utf-8')
            start_from_staging(spec, out)
            self.assertEqual(spec['resume']['completed'], [])
            self.assertEqual(spec['resume']['pose'], parked)
            campaign = OpenCampaignMotion(spec, out/'new-events.jsonl')
            try:
                self.assertEqual(campaign.index, -1)
                self.assertEqual(recovery_start_hint(spec)[1], 'CLOCK')
                staging_legs = plan_return(parked, 'CLOCK', spec['cases'][0], WIDTHS)
                self.assertEqual([leg.phase for leg in staging_legs], ['reverse_alignment', 'forward_landing'])
                self.assertGreater(min(leg.minimum_gap_m for leg in staging_legs), .045)
                held = (2.275080, .480193, -3.130476)
                recovery_legs = plan_return(held, 'CLOCK', spec['cases'][0], WIDTHS)
                self.assertEqual([leg.phase for leg in recovery_legs], ['forward_landing'])
                self.assertGreater(recovery_legs[0].minimum_gap_m, .055)
                short_reverse_stop = (2.3080407, .2388452, 3.1380862)
                replanned, = plan_return(short_reverse_stop, 'CLOCK', spec['cases'][0], WIDTHS,
                                         resume_landing=True)
                self.assertEqual(replanned.phase, 'forward_landing')
                self.assertLess(replanned.distance_m, 1.20)
                self.assertGreater(replanned.minimum_gap_m, .045)
                for a, b in zip(spec['cases'], spec['cases'][1:]):
                    self.assertTrue(plan_return(predicted_finish(a), a['direction'], b, WIDTHS))
            finally:
                campaign.close()
            trace.write_text('motion_applied_mode,actuation_allowed\ndrive,1\n', encoding='utf-8')
            with self.assertRaises(ValueError):
                start_from_staging(spec, out)

    def test_recovery_admits_a_fresh_independent_pose_near_the_verified_finish(self):
        spec = shakedown(41, 2)
        first, second = spec['cases']
        finish = predicted_finish(first)
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            path = Path(tmp)
            (path/'campaign.json').write_text(json.dumps(spec), encoding='utf-8')
            (path/'summary.json').write_text('{"recording_drops":0,"motion_sensor_drops":0}', encoding='utf-8')
            events = [dict(kind='trial_finished', index=0, case=first['id'], pose=finish),
                      dict(kind='transfer_planned', index=0)]
            (path/'campaign-events.jsonl').write_text('\n'.join(map(json.dumps, events)), encoding='utf-8')
            resume = resume_shakedown(path)
            shared = SharedTelemetry(360, Pose(), 1., .32)
            perception = SimpleNamespace(shared=shared)
            initial = dict(race_mode='free', navigation_direction=first['direction'])
            hint, direction = recovery_start_hint(resume)
            self.assertEqual(direction, 'CLOCK')
            self.assertAlmostEqual(hint.x, finish[0]-1.5)
            for offset, phase in ((.03, 'settle'), (.12, 'held')):
                campaign = OpenCampaignMotion(resume, path/'test-events.jsonl')
                self.addCleanup(campaign.close)
                p = body_state((finish[0]+offset, *finish[1:]), first['side_index'], 100.)
                result = campaign.before_plan(perception, p, initial, None, 100., fixture_layout(first, 100.))
                self.assertTrue(result['brake'])
                self.assertEqual(campaign.phase, phase)
                if phase == 'settle':
                    self.assertEqual(campaign.transfer_target['id'], second['id'])

    def test_resume_uses_the_braked_corner_pose_and_checks_the_short_remaining_route(self):
        spec = shakedown(20261129, 6)
        stop = (.31710, .40540, -1.00182)
        corner_case, target = spec['cases'][3:5]
        side = corner_case['side_index']
        local = rotate_pose(stop, -side % 4)
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            path = Path(tmp)
            (path/'campaign.json').write_text(json.dumps(spec), encoding='utf-8')
            (path/'summary.json').write_text('{"recording_drops":0,"motion_sensor_drops":0}', encoding='utf-8')
            events = [dict(kind='trial_finished', index=i, case=case['id'], pose=predicted_finish(case))
                      for i, case in enumerate(spec['cases'][:4])]
            events.append(dict(kind='transfer_planned', index=3, t=90.,
                               phases=['forward_return', 'forward_landing']))
            (path/'campaign-events.jsonl').write_text('\n'.join(map(json.dumps, events)), encoding='utf-8')
            (path/'motion-owner.json').write_text(json.dumps(dict(simulated_outputs=False, sensor_drops=0,
                trace_drops=0,last_control_tick=100.)), encoding='utf-8')
            (path/'localization-owner.json').write_text(json.dumps(dict(
                otos_outputs=[[100.1+.045*i, *local, 0., 0., 0.] for i in range(5)])), encoding='utf-8')
            ledger = path/'drive_commands.csv'
            header = 't,motion_applied_mode,actuation_allowed,reason\n'
            ledger.write_text(header+'100.01,brake,0,open_transfer_wait_for_clear_sweeps\n', encoding='utf-8')
            resume = resume_shakedown(path)['resume']
            self.assertEqual(resume['completed'], [case['id'] for case in spec['cases'][:4]])
            self.assertTrue(resume['resume_corner'])
            self.assertLess(math.dist(resume['pose'], stop), 1e-8)
            leg, = plan_return(resume['pose'], corner_case['direction'], target, WIDTHS, resume_corner=True)
            self.assertEqual(leg.phase, 'forward_landing')
            self.assertLess(leg.distance_m, 1.40)
            self.assertGreater(leg.minimum_gap_m, .055)
            ledger.write_text(header+'100.01,drive,1,ok\n', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'verified braked stop'):
                resume_shakedown(path)

    def test_resume_final_return_uses_stationary_pose_after_a_cleared_obstruction(self):
        spec = shakedown(20261129, 1, start_case='top-clock-outer-1')
        spec['return_to_start'] = True
        case, = spec['cases']
        stop = (1.492, 2.713, .013)
        local = rotate_pose(stop, -case['side_index'] % 4)
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            path = Path(tmp)
            (path/'campaign.json').write_text(json.dumps(spec), encoding='utf-8')
            (path/'summary.json').write_text('{"recording_drops":0,"motion_sensor_drops":0}', encoding='utf-8')
            events = [dict(kind='trial_finished', index=0, case=case['id'], t=80.),
                      dict(kind='transfer_obstruction', index=0, pose=(.417, .534, 2.176), t=90.)]
            (path/'campaign-events.jsonl').write_text('\n'.join(map(json.dumps, events)), encoding='utf-8')
            (path/'motion-owner.json').write_text(json.dumps(dict(
                simulated_outputs=False, sensor_drops=0, trace_drops=0, recorder_drops=0,
                last_control_tick=100., shutdown_exitcode=0, shutdown_join_timed_out=False)), encoding='utf-8')
            odometry = path/'localization-owner.json'
            samples = [[100.1+.045*i, *local, 0., 0., 0.] for i in range(5)]
            odometry.write_text(json.dumps(dict(otos_outputs=samples)), encoding='utf-8')

            resume = resume_shakedown(path)['resume']
            self.assertEqual(resume['completed'], [case['id']])
            self.assertLess(math.dist(resume['pose'], stop), 1e-8)
            leg, = plan_return(resume['pose'], case['direction'], case, WIDTHS)
            self.assertEqual(leg.phase, 'forward_landing')
            self.assertLess(leg.distance_m, .30)

            samples[-1][4] = .10
            odometry.write_text(json.dumps(dict(otos_outputs=samples)), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'stationary pose'):
                resume_shakedown(path)

    def test_nearby_start_box_hold_allows_a_checked_alignment_only_before_propulsion(self):
        spec = shakedown(20261129, 1, start_case='top-clock-outer-1')
        case, = spec['cases']
        local = (1.2067, .3377, -3.1327)
        samples = [[100.15+i*.04, *local, 0., 0., 0.] for i in range(5)]
        raw = dict(otos=[dict(received_t=100.35+i*.007, admitted_to_control=True,
                             velocity_mps_dps=(0.,0.,0.)) for i in range(3)])
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            path = Path(tmp)
            (path/'campaign.json').write_text(json.dumps(spec), encoding='utf-8')
            (path/'campaign-events.jsonl').write_text(json.dumps(dict(
                kind='held', index=0, t=100., reason='open_campaign_start_mismatch')), encoding='utf-8')
            (path/'motion-owner.json').write_text(json.dumps(dict(
                simulated_outputs=False, sensor_drops=0, trace_drops=0, shutdown_exitcode=0,
                shutdown_join_timed_out=False, last_control_tick=100.02)), encoding='utf-8')
            (path/'localization-owner.json').write_text(json.dumps(dict(otos_outputs=samples)), encoding='utf-8')
            trace = path/'drive_commands.csv'
            header = 't,actuation_allowed,motion_applied_mode\n'
            with patch('run_open_shakedown.load_capture', return_value=(raw, 0)):
                trace.write_text(header+'100.02,0,brake\n', encoding='utf-8')
                result = start_from_transfer_stop(dict(spec), path)['resume']
                self.assertEqual(result['index'], -1)
                self.assertEqual(result['frame_side'], case['side_index'])
                self.assertTrue(plan_return(result['pose'], case['direction'], case, WIDTHS))
                trace.write_text(header+'99.90,1,drive_brake\n100.02,0,brake\n', encoding='utf-8')
                with self.assertRaisesRegex(ValueError, 'verified hardware brake'):
                    start_from_transfer_stop(dict(spec), path)

    def test_uncertain_layout_stops_after_the_scored_finish(self):
        spec = shakedown(20261129, 1)
        case = spec['cases'][0]
        initial = dict(race_mode='free', navigation_direction=case['direction'])
        shared = SharedTelemetry(360, Pose(), 1., .32)
        perception = SimpleNamespace(shared=shared)
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            campaign = OpenCampaignMotion(spec, Path(tmp)/'events.jsonl')
            try:
                start = body_state(case['rear_axle_pose_m_rad'], case['side_index'], 100.)
                self.assertIsNone(campaign.before_plan(perception, start, initial, None, 100., fixture_layout(case, 100.)))
                shared.smart_parking['state'] = 'free_race_done'
                finish = body_state(predicted_finish(case), case['side_index'], 120.)
                weak = fixture_layout(case, 120.)
                weak['sections']['left']['classification'] = 'unknown'
                command = campaign.before_plan(perception, finish, initial, None, 120., weak)
                self.assertTrue(command['brake'])
                self.assertEqual(campaign.phase, 'verify')
                command = campaign.before_plan(perception, finish, initial, None, 122.1, weak)
                self.assertTrue(command['brake'])
                self.assertEqual(campaign.phase, 'held')
                self.assertEqual(campaign.failure, 'open_transfer_physical_layout_unverified')
                self.assertIsNone(campaign.future)
            finally:
                campaign.close()

    def test_failed_return_planner_holds_once_after_the_scored_finish(self):
        spec = shakedown(20261129, 1)
        case = spec['cases'][0]
        perception = SimpleNamespace(shared=SharedTelemetry(360, Pose(), 1., .32))
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            campaign = OpenCampaignMotion(spec, Path(tmp)/'events.jsonl')
            self.addCleanup(campaign.close)
            campaign.phase = 'settle'
            campaign._rest = lambda *args: True
            campaign.future = Future()
            campaign.future.set_exception(TypeError('Incompatible installed planner'))
            stopped = body_state(predicted_finish(case), case['side_index'], 120.)
            with patch('open_campaign_motion.traceback.print_exc') as report:
                self.assertTrue(campaign.before_plan(perception, stopped, {}, None, 120., {})['brake'])
                self.assertTrue(campaign.before_plan(perception, stopped, {}, None, 120.01, {})['brake'])
                report.assert_called_once_with()
            self.assertEqual(campaign.failure, 'open_transfer_planner_failed')
            self.assertIsNone(campaign.future)
            event, = [json.loads(line) for line in campaign.events.read_text().splitlines()]
            self.assertEqual(event['kind'], 'held')

    def test_finish_transfer_and_rearm_switch_coordinate_frame(self):
        args = parse_args(['--no-drive-control', '--no-camera-color'])
        shared = SharedTelemetry(360, Pose(), 1., .32)
        shared.drivebase_brake_since = lambda t: t-.50
        shared.race_timing['run_start_t'] = 100.
        resets = []
        estimator = SimpleNamespace(reset=lambda: resets.append(threading.current_thread()))
        perception = SimpleNamespace(shared=shared, args=args, _competition_measurement_started=True,
                                     competition_estimator=estimator)
        spec = shakedown(41, 2)
        first, second = spec['cases']
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            campaign = OpenCampaignMotion(spec, Path(tmp)/'events.jsonl')
            try:
                initial = dict(race_mode='free', navigation_direction=first['direction'])
                first_pose = body_state(first['rear_axle_pose_m_rad'], first['side_index'], 100.)
                self.assertIsNone(campaign.before_plan(perception, first_pose, initial, None, 100., fixture_layout(first, 100.)))
                shared.smart_parking['state'] = 'free_race_done'
                actual = predicted_finish(first)
                state = body_state(actual, first['side_index'], 120.)
                self.assertTrue(campaign.before_plan(perception, state, initial, None, 120., fixture_layout(first, 120.))['brake'])

                def scan(*a):
                    campaign.scan_stamp = a[-1]-.045
                    return np.empty((0,2))

                campaign._scan = scan
                speed = curvature = 0.
                command_count = 0
                dt = .02
                for tick in range(1800):
                    now = 120.+(tick+1)*dt
                    state = body_state(actual, first['side_index'], now, speed, speed*curvature)
                    command = campaign.before_plan(perception, state, initial, None, now, fixture_layout(first, now))
                    if campaign.phase == 'rearm' or campaign.done:
                        break
                    if campaign.future is not None:
                        time.sleep(.001)
                    target = command['target_speed_mps']
                    command_count += abs(target) > .05
                    speed += max(-1.4*dt, min(1.4*dt, target-speed))
                    curvature += dt/.075*(command.get('curvature', 0.)-curvature)
                    x,y,h = actual
                    delta = dt*speed*curvature
                    actual = x+dt*speed*math.cos(h+delta/2), y+dt*speed*math.sin(h+delta/2), h+delta
                self.assertEqual(campaign.phase, 'rearm', (campaign.failure, actual))
                self.assertTrue(command['brake'])
                self.assertEqual(resets, [])
                self.assertTrue(campaign.before_plan(perception, state, initial, None, now,
                                                     fixture_layout(first, now))['brake'])
                campaign.rearm(perception, lambda: now+.3)
                self.assertEqual(resets, [threading.main_thread()])
                self.assertEqual(campaign.phase, 'start')
                self.assertGreater(command_count, 20)
                self.assertEqual(campaign.frame_side, second['side_index'])
                self.assertFalse(perception._competition_measurement_started)
                self.assertFalse(shared.competition_start_snapshot()['processing_allowed'])
                self.assertEqual(shared.race_timing['run_start_t'], 0.)
                self.assertTrue(command['brake'])
                self.assertLess(math.dist(actual[:2], second['rear_axle_pose_m_rad'][:2]), .018)
                fresh = body_state(actual, second['side_index'], now+3.)
                self.assertIsNone(campaign.before_plan(perception, fresh, initial, None, now+3., fixture_layout(second, now+3.)))
            finally:
                campaign.close()

    def test_reversal_uses_signed_curvature_and_waits_at_each_endpoint(self):
        spec = shakedown(41, 3)
        second, third = spec['cases'][1:]
        pieces = plan_return(predicted_finish(second), second['direction'], third, WIDTHS)
        arcs = [item for item in pieces if item.phase == 'turnaround']
        self.assertEqual([item.travel for item in arcs], [1,-1,1])
        for leg in arcs:
            follower = TransferFollower(leg, tuple(spec['island_field_m']))
            reason, speed, curvature = follower.command(leg.points[0], 0., np.empty((0,2)))
            self.assertEqual(reason, 'ok')
            self.assertEqual(math.copysign(1., speed), leg.travel)
            self.assertGreater(abs(curvature), 3.)
            follower.index = len(follower.path)-2
            reason, speed, _ = follower.command(leg.points[-1], .15, np.empty((0,2)))
            self.assertEqual((reason, speed), ('endpoint', 0.))


if __name__ == '__main__':
    unittest.main()
