import json
import math
import os
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from threading import RLock

from competition_obstacle_runtime import CompetitionObstacleRuntime, DepthFeed
from discovery_speed_profile import DiscoverySpeedProfile, FRONT_FROM_AXLE_M, LIDAR_FROM_AXLE_M
from depth_seat_clearance import FLOOR_PLACEMENT_MASK, LENS_HEIGHT, seat_volume_mask
from live_perception_navigation import CompetitionObstaclePlan, FloorClearancePublisher, SignPublisher
from short_seat_background import background_support, HEIGHTS, SWEEP_OFFSETS
from bay_face_pose import fit_visible_bay_pose
from run_open_shakedown import open_runtime_environment
from integrated_localization import ObstacleTranslationAgreement
import numpy as np
from robot_core import navigation_global as navigation
from robot_core import otos_acquisition
from robot_core.competition_estimator import make_worker
from robot_core.competition_parking import (Bay, Motion, ObstacleBayLaunch, ParkingDividerCorrection, ParkingManeuver,
                                            Position, stationary_otos_window)
from robot_core.international_rules import StartButton
from robot_core.localization_process import IndependentEstimator
from robot_core.motion_process import CompetitionMotion, FieldPose, MotionView
from robot_core.parking_control import LaneApproachControl, race_lane_stop_speed_cap
from robot_core.perception import Pose, RobotPerception, ScanSnapshot, SharedTelemetry, obstacle_slots, parse_args


class SignMailbox:
    def __init__(self):
        self.payload = None

    def put(self, payload, _):
        self.payload = json.loads(json.dumps(payload))
        return True

    def take(self, sequence, *, hint):
        return (sequence+1, self.payload, b'') if self.payload is not None else None


class TranslationAgreementTests(unittest.TestCase):
    def test_requires_two_qualified_under_reads_and_three_moving_recovery_intervals(self):
        guard = ObstacleTranslationAgreement()
        quality = dict(walls=3, median_residual_mm=8., p80_residual_mm=22.)
        map_x, otos_x = 1., 1.

        def sweep(index, distance=.064, optical=.064, walls=3):
            nonlocal map_x, otos_x
            stamp = 5.+index*.067
            map_x += distance
            otos_x += optical
            for time in (stamp-.003,stamp+.003):
                guard.raw_otos.append(Pose(t=time, x=otos_x, h=0.))
            return guard.observe(stamp, stamp+.050, np.array([map_x,1.,0.]), dict(quality,walls=walls))

        self.assertFalse(sweep(0))
        self.assertFalse(sweep(1, optical=.025))
        self.assertTrue(sweep(2, optical=.025))
        self.assertTrue(sweep(3, walls=2))
        self.assertTrue(sweep(4, distance=0., optical=0.))
        self.assertTrue(sweep(5))
        self.assertTrue(sweep(6))
        self.assertFalse(sweep(7))
        self.assertEqual([event['blocked'] for event in guard.events], [True,False])


class PlannerPoseTimingTests(unittest.TestCase):
    def test_planner_checks_freshness_after_reading_the_posterior(self):
        estimator = IndependentEstimator.__new__(IndependentEstimator)
        estimator.guard = RLock()
        estimator.process = Mock()
        estimator.field = FieldPose(record_failures=True)
        posterior = dict(row=[100.019, 1.5, 1.5, 0., 0., 0., 0., 0.],
                         last_source=100.019, last_map=99.95, xy_sigma_m=.03,
                         translation_quality=None)

        def publish_during_refresh(field):
            field.snapshot = posterior

        estimator.reader = SimpleNamespace(refresh=publish_during_refresh)
        with patch('robot_core.localization_process.pipe_has_live_writer', return_value=True):
            with self.assertRaisesRegex(ValueError, 'Fusion state stale'):
                estimator.sample(100.)
            with patch('robot_core.localization_process.time.monotonic', return_value=100.021):
                self.assertEqual(estimator.sample().t, 100.019)
            with patch('robot_core.localization_process.time.monotonic', return_value=100.145):
                with self.assertRaisesRegex(ValueError, 'Fusion state stale'):
                    estimator.sample()


class BayLaunchTests(unittest.TestCase):
    bay = Bay(.3275, .345)

    def test_wide_join_brake_releases_only_after_settling_and_fresh_clear_sweeps(self):
        args = parse_args([])
        args.collision_lidar_active_hard_brake = True
        args.collision_lidar_active_hard_brake_hold_s = 1.
        pose = Pose(t=100., otos_status_raw=1)
        owner = SharedTelemetry(360, pose, 1., .32)
        owner.race_timing["phase"] = "navigation"
        owner.drive_command_preview.update(source="navigation", reason="ok", brake=False)
        deadman = dict(active=True, fresh=True)

        def motion(now, handoff="wide_bay_join"):
            command = dict(t=now, enabled=True, preview_only=True, source="navigation", reason="ok",
                           target_speed_mps=.26, raw_target_speed_mps=.26, drive_handoff_phase=handoff)
            return owner._evaluate_drive_command(args, now, command, deadman, {})

        def sweep(t, *, points=0, status="miss"):
            owner.update_collision_lidar_sample(dict(usable=True, scan_t=t, status=status,
                point_count=points, warning_point_count=points, hit=bool(points), warning_hit=bool(points)), args, t)

        for t in (100., 100.067, 100.134):
            sweep(t, points=30, status="hit")
        self.assertEqual(motion(100.134)["reason"], "collision_lidar_hard_brake")
        sweep(100.38)
        sweep(100.44, status="empty")
        owner.otos = Pose(t=100.44, otos_status_raw=1)
        self.assertEqual(motion(100.44)["reason"], "collision_lidar_hard_brake")
        sweep(100.50)
        sweep(100.56)
        owner.otos = Pose(t=100.56, vx=.05, otos_status_raw=1)
        self.assertEqual(motion(100.56)["reason"], "collision_lidar_hard_brake")
        owner.otos = Pose(t=100.57, otos_status_raw=1)
        self.assertEqual(motion(100.57, "")["reason"], "collision_lidar_hard_brake")
        self.assertEqual(motion(100.57)["reason"], "ok")

    def test_held_official_start_waits_for_the_ready_cue(self):
        motion = CompetitionMotion.__new__(CompetitionMotion)
        motion.args = SimpleNamespace(official_run=True)
        motion.heartbeat = SimpleNamespace(value=0.)
        motion.start_ready_until = SimpleNamespace(value=0.)
        motion.ready_led_since = motion.ready_led_deadline = 0.
        button = StartButton(accept_active_at_boot=True)

        def held_poll(now, *, good_otos=True, pipeline_ready=True):
            motion.last_raw_otos_t = now-.005
            motion.last_good_otos_t = now-(.005 if good_otos else .065)
            motion.heartbeat.value = now-.005
            ready = motion.start_inputs_ready(now, now-.020, pipeline_ready=pipeline_ready)
            if not ready:
                button.pressed_samples = 0
                return False
            return button.observe(True)

        self.assertFalse(held_poll(9., pipeline_ready=False))
        self.assertFalse(held_poll(11., pipeline_ready=False))
        self.assertFalse(held_poll(12.))
        self.assertEqual(motion.start_ready_until.value, 0.)
        for i in range(1, 100):
            self.assertFalse(held_poll(12.+i*.02))
        self.assertFalse(held_poll(14.))
        self.assertGreater(motion.start_ready_until.value, 14.)
        self.assertFalse(held_poll(14.02, good_otos=False))
        self.assertEqual(motion.start_ready_until.value, 0.)
        for i in range(100):
            self.assertFalse(held_poll(14.04+i*.02))
        self.assertFalse(held_poll(16.041))
        self.assertTrue(held_poll(16.061))

    def test_prewarmed_obstacle_inputs_require_live_frames_and_the_start_epoch(self):
        runtime = CompetitionObstacleRuntime(Path('unused'), 'calibration.json', 'kernels.so')
        runtime.worker = Mock()
        runtime.worker.poll.return_value = None
        runtime.ready.set()
        for source in ('rgb', 'left'):
            self.assertFalse(runtime.admit_input(source, 10.02, 10.0))
        self.assertFalse(runtime.inputs_ready(10.03))
        self.assertFalse(runtime.admit_input('right', 10.02, 10.0))
        self.assertTrue(runtime.inputs_ready(10.03))
        self.assertFalse(runtime.inputs_ready(10.32))
        runtime.allow_inputs_after(10.600)
        depth = DepthFeed(Mock(), lambda received, captured: runtime.admit_input('right', received, captured))
        depth.details['unit_confirmed'] = True
        depth.write(10_650_000_000, (b'old',))
        self.assertFalse(runtime.admit_input('rgb', 10.62, 10.59))
        self.assertEqual(runtime.first_measurements, {})
        depth.mailbox.put.assert_not_called()
        depth.write(10_670_000_000, (b'fresh',))
        self.assertAlmostEqual(runtime.first_measurements['right']['captured'], 10.610)
        depth.mailbox.put.assert_called_once()
        self.assertTrue(runtime.admit_input('rgb', 10.65, 10.61))
        runtime.worker.poll.return_value = 1
        self.assertFalse(runtime.inputs_ready(10.68))

    def test_obstacle_direction_is_bound_without_starting_a_new_worker(self):
        slots = obstacle_slots(parse_args([]))
        for direction in ('CLOCK', 'COUNTER'):
            runtime = CompetitionObstacleRuntime(Path('unused'), 'calibration.json', 'kernels.so')
            runtime.slots, runtime.signs, runtime.worker = slots, SignMailbox(), Mock()
            runtime.select(direction)
            self.assertIsNone(runtime.plan)
            runtime.ready.set()
            runtime.select(direction)
            self.assertEqual(runtime.plan.consumer.direction, direction)
            self.assertEqual(runtime.direction, direction)
            plan = runtime.plan
            runtime.select(direction)
            self.assertIs(runtime.plan, plan)
            self.assertIsNone(runtime.launch)

    def run_departure(self, direction, outer_axle, rear_gap, *, slip=False, first_sign=None):
        sign = 1 if direction == "CLOCK" else -1
        pose = Position(self.bay.center+sign*(self.bay.gap/2-.0335-rear_gap),
                        outer_axle-1.5, math.pi if sign > 0 else 0.)
        launch = ObstacleBayLaunch(self.bay, pose, direction)
        launch.consider_departure_sign(first_sign)
        speed = 0.
        commands = []
        closest = [float("inf"), float("inf")]
        for i in range(260):
            requested, steer = launch.step(pose, i*.025, abs(speed), 0.)
            commands.append((launch.phase, requested, steer))
            gaps = self.bay.divider_clearances(pose)
            closest = [min(a, b) for a,b in zip(closest, gaps)]
            self.assertGreaterEqual(min(gaps), 0.)
            if launch.clear_of_bay(pose):
                self.assertGreaterEqual(min(y for _,y in self.bay.outline(pose)), -1.5+self.bay.depth+.012)
                mapped = SimpleNamespace(x=pose.x, y=pose.y, h=math.degrees(pose.yaw), map_age_s=.04)
                self.assertTrue(launch.agrees_with_map(pose, mapped))
                self.assertFalse(launch.map_handoff_ready(pose, mapped, 100.))
                mapped.map_age_s = .05
                self.assertFalse(launch.map_handoff_ready(pose, mapped, 100.01))
                mapped.map_age_s = .02
                self.assertTrue(launch.map_handoff_ready(pose, mapped, 100.05))
                mapped.x += .07
                self.assertFalse(launch.agrees_with_map(pose, mapped))
                self.assertFalse(launch.map_handoff_ready(pose, mapped, 100.06))
                return launch, commands, closest
            speed = requested
            if speed:
                # Inject a front-wheel slide during the first forward attempt.
                applied = 0. if slip and speed > 0 and not launch.retries else steer
                fraction = abs(applied)/.80 if launch.phase == 'pursuit' else 1.
                pose = Motion(pose, abs(speed)*.025, 1 if speed > 0 else -1, applied, fraction).end
        self.fail((direction, pose, launch.phase, launch.reason, closest, commands[-4:]))

    def test_departure_envelope_in_both_directions(self):
        for direction in ("CLOCK", "COUNTER"):
            for outer_axle in (.115, .130, .145):
                for rear_gap in (.001, .006, .021):
                    with self.subTest(direction=direction, outer_axle=outer_axle, rear_gap=rear_gap):
                        launch, _, _ = self.run_departure(direction, outer_axle, rear_gap)
                        self.assertEqual(launch.retries, 0)
                        self.assertLess(launch.travel, .30)

    def test_stop_set_steering_reverse_and_retry_after_understeer(self):
        for direction in ("CLOCK", "COUNTER"):
            with self.subTest(direction=direction):
                launch, commands, closest = self.run_departure(direction, .130, .006, slip=True)
                reversing = next(i for i, (_, speed, _) in enumerate(commands) if speed < 0.)
                self.assertGreaterEqual(reversing, 8)
                self.assertGreaterEqual(sum(speed == 0. for _, speed, _ in commands[:reversing]), 8)
                self.assertEqual(commands[reversing-1], ("reverse_steering", 0., -launch.forward_steer))
                self.assertEqual(launch.retries, 1)
                self.assertGreater(min(closest), 0.)

    def test_known_sign_hands_off_to_pursuit_at_60_degrees_without_waiting(self):
        for direction in ('CLOCK', 'COUNTER'):
            launch, commands, _ = self.run_departure(direction, .130, .006,
                                                      first_sign=dict(id='first', color='GREEN'))
            self.assertEqual(launch.pullout_deg, 60)
            self.assertIn('pursuit', [phase for phase, _, _ in commands])
            self.assertTrue(all(speed > 0. for _, speed, _ in commands))

    def test_unconfirmed_holds_at_checkpoint_before_creeping_out(self):
        pose = Position(.4605, -1.370, math.pi)
        launch = ObstacleBayLaunch(self.bay, pose, 'CLOCK')
        self.assertEqual(launch.step(pose, 10., 0., 0.)[0], .16)
        observation = Motion.turn(pose, math.radians(119.9), 1).end
        launch.previous = observation
        self.assertEqual(launch.step(observation, 11., .12, 0.)[0], 0.)
        self.assertEqual(launch.phase, 'observing')
        self.assertEqual(launch.step(observation, 11.1, 0., 0.)[0], 0.)
        self.assertEqual(launch.step(observation, 11.25, 0., 0.)[0], 0.)
        self.assertEqual(launch.step(observation, 12.24, 0., 0.)[0], 0.)
        self.assertEqual(launch.step(observation, 12.26, 0., 0.)[0], .16)
        self.assertEqual(launch.phase, 'pursuit')

    def test_ready_bay_starts_on_first_tick_without_a_confirmed_sign(self):
        raw = Pose(t=100., x=.4605, y=-1.370, h=180.)
        anchor = Pose(t=100.)
        shared = Mock(otos=raw, anchor_version=1, lock=RLock(), unpark={})
        shared._simple_drive_deadman.return_value = dict(active=True, fresh=True)
        estimator = Mock()
        estimator.sample.return_value = None
        estimator.field.history.fault_t = 0.
        estimator.bus.bay_pose.take.return_value = (0, None)
        detector = Mock()
        detector.ready.is_set.return_value = True
        detector.sample.return_value = (), True
        detector.plan.first_departure_sign.return_value = None
        args = parse_args(['--no-drive-control', '--race-mode', 'obstacle'])
        owner = SimpleNamespace(args=args, shared=shared, competition_estimator=estimator,
                                _obstacle_launch=(1, 100., ObstacleBayLaunch(
                                    self.bay, Position(raw.x, raw.y, math.pi), 'CLOCK')),
                                _refresh_control_runtime_payload=Mock())
        with patch('robot_core.perception.time.monotonic', return_value=100.01), \
                patch('robot_core.perception.local_to_display_pose', return_value=raw):
            RobotPerception._continue_obstacle_bay_launch(owner, anchor, 1, 'CLOCK', detector, {})
        detector.plan.first_departure_sign.assert_called_once()
        cmd = shared._publish_drive_preview_locked.call_args.args[0]
        self.assertEqual(cmd['target_speed_mps'], .16)
        self.assertTrue(cmd['bay_initial_brake_release'])
        self.assertFalse(estimator.bus.parked_signs.value)

    def test_qualified_sign_during_observation_releases_hold(self):
        pose = Position(.4605, -1.370, math.pi)
        launch = ObstacleBayLaunch(self.bay, pose, 'CLOCK')
        observation = Motion.turn(pose, math.radians(119.9), 1).end
        launch.previous = observation
        launch.step(observation, 11., .12, 0.)
        launch.consider_departure_sign(dict(id='first_red', color='RED'))
        self.assertEqual(launch.step(observation, 11.1, 0., 0.)[0], 0.)
        self.assertGreater(launch.step(observation, 11.25, 0., 0.)[0], 0.)
        self.assertEqual(launch.phase, 'pursuit')

    def test_normal_planner_can_take_over_at_measured_sixty_with_map_support(self):
        start = Position(.4605, -1.370, math.pi)
        launch = ObstacleBayLaunch(self.bay, start, 'CLOCK')
        before = Motion.turn(start, math.radians(121.), 1).end
        checkpoint = Motion.turn(start, math.radians(119.9), 1).end
        mapped = SimpleNamespace(x=checkpoint.x, y=checkpoint.y,
                                 h=math.degrees(checkpoint.yaw), map_age_s=.04)
        self.assertFalse(launch.clear_of_bay(checkpoint))
        self.assertFalse(launch.ready_for_navigation(checkpoint))
        launch.consider_departure_sign(dict(id='first', color='GREEN'))
        self.assertFalse(launch.ready_for_navigation(before))
        self.assertTrue(launch.ready_for_navigation(checkpoint))
        self.assertFalse(launch.map_handoff_ready(checkpoint, mapped, 2., require_clear=False))
        self.assertTrue(launch.map_handoff_ready(checkpoint, mapped, 2.06, require_clear=False))
        mapped.x += .07
        self.assertFalse(launch.map_handoff_ready(checkpoint, mapped, 2.12, require_clear=False))

    def test_inner_lane_at_first_gate_keeps_the_checked_turn_until_ninety(self):
        for direction, side in (('CLOCK', 1), ('COUNTER', -1)):
            pose = Position(self.bay.center+side*(self.bay.gap/2-.0395), -1.37, math.pi if side > 0 else 0.)
            launch = ObstacleBayLaunch(self.bay, pose, direction)
            launch.consider_departure_sign(dict(id='inside', departure_lane_m=.8, departure_at_first_gate=True))
            seen_sixty = False
            for index in range(120):
                turn = launch.turned_degrees(pose)
                if launch.ready_for_navigation(pose):
                    self.assertGreaterEqual(turn, 90.)
                    break
                speed, steer = launch.step(pose, index*.01, .20, 0.)
                self.assertGreater(speed, 0., launch.reason)
                self.assertLessEqual(speed, .24)
                self.assertEqual(steer, side*.8)
                seen_sixty |= 60. <= turn < 90.
                pose = Motion(pose,speed*.01,1,steer).end
            else:
                self.fail(f'{direction} did not reach the checked 90 degree handoff')
            self.assertTrue(seen_sixty)

    def test_bay_progress_times_out_at_rest_even_after_initial_motion(self):
        pose = Position(.4605,-1.37,math.pi)
        launch = ObstacleBayLaunch(self.bay,pose,'CLOCK')
        self.assertEqual(launch.step(pose,1.,0.,0.)[0],.16)
        self.assertEqual(launch.step(pose,3.51,0.,0.),(0.,0.))
        self.assertEqual(launch.reason,'bay_travel_stall')
        moving = ObstacleBayLaunch(self.bay,pose,'CLOCK')
        moving.step(pose,1.,0.,0.)
        moved = Motion(pose,.020,1,.80).end
        moving.step(moved,1.3,0.,0.)
        self.assertEqual(moving.step(moved,3.55,0.,0.)[0],.24)
        self.assertEqual(moving.step(moved,3.81,0.,0.),(0.,0.))
        self.assertEqual(moving.reason,'bay_travel_stall')
        self.assertEqual(moving.phase, 'brake_for_reverse')

    def test_mid_turn_stall_backs_up_with_a_checked_arc_and_retries(self):
        start = Position(.195, -1.368, math.radians(-.57))
        launch = ObstacleBayLaunch(self.bay, start, 'COUNTER')
        pose = Position(.253, -1.345, math.radians(35.08))
        launch.previous = pose
        launch.step(pose, 1., 0., 0.)
        self.assertEqual(launch.step(pose, 3.51, 0., 0.), (0., 0.))
        self.assertEqual(launch.phase, 'brake_for_reverse')
        launch.step(pose, 3.52, 0., 0.)
        launch.step(pose, 3.68, 0., 0.)
        speed, steer = launch.step(pose, 3.85, 0., 0.)
        self.assertEqual((speed, steer), (-.10, -.80))
        self.assertTrue(self.bay.route_clear(Motion(pose, launch.reverse_target+.016, -1, steer), ()))
        retreated = Motion(pose, launch.reverse_target+.001, -1, steer).end
        self.assertEqual(launch.step(retreated, 4.25, 0., 0.)[0], 0.)
        launch.step(retreated, 4.26, 0., 0.)
        self.assertGreater(launch.step(retreated, 4.42, 0., 0.)[0], 0.)
        self.assertEqual(launch.phase, 'turning')

    def test_reverse_breakaway_and_forward_retry_have_separate_watchdogs(self):
        start = Position(.4605, -1.370, math.pi)
        launch = ObstacleBayLaunch(self.bay, start, 'CLOCK')
        pose = Motion(start, .100, 1, .80, .60).end
        launch.previous = pose
        launch.phase = 'brake_for_reverse'
        launch.step(pose, 1., 0., 0.)
        launch.step(pose, 1.15, 0., 0.)
        self.assertEqual(launch.step(pose, 1.32, 0., 0.)[0], -.10)
        self.assertEqual(launch.step(pose, 1.72, 0., 0.)[0], -.10)
        for at, travelled in ((1.85, .006), (2.05, .016), (2.23, .024), (2.36, .033)):
            reverse = Motion(pose, travelled, -1, launch.reverse_steer).end
            self.assertEqual(launch.step(reverse, at, .05, 0.)[0], -.10)
        reverse = Motion(pose, launch.reverse_target+.001, -1, launch.reverse_steer).end
        self.assertEqual(launch.step(reverse, 2.50, .04, 0.)[0], 0.)
        launch.step(reverse, 2.55, 0., 0.)
        self.assertGreater(launch.step(reverse, 2.70, 0., 0.)[0], 0.)
        self.assertEqual(launch.step(reverse, 3.56, 0., 0.)[0], 0.)
        self.assertEqual(launch.reason, 'bay_forward_retry_breakaway')
        self.assertEqual(launch.phase, 'brake_for_reverse')

    def test_reverse_stops_on_lost_progress_and_honours_the_clearance_veto(self):
        start = Position(.4605, -1.370, math.pi)
        for unsafe in (False, True):
            with self.subTest(unsafe=unsafe):
                bay = Mock(wraps=self.bay)
                launch = ObstacleBayLaunch(bay, start, 'CLOCK')
                pose = Motion(start, .100, 1, .80, .60).end
                launch.previous = pose
                launch.phase = 'brake_for_reverse'
                for at in (1., 1.15, 1.32):
                    launch.step(pose, at, 0., 0.)
                moved = Motion(pose, .007, -1, launch.reverse_steer).end
                self.assertEqual(launch.step(moved, 1.62, .05, 0.)[0], -.10)
                if unsafe:
                    bay.route_clear.return_value = False
                self.assertEqual(launch.step(moved, 2.03, 0., 0.)[0], 0.)
                self.assertEqual(launch.phase, 'brake_for_retry' if unsafe else 'hold')

    def test_unresolved_close_gate_retraces_then_can_recover_from_a_late_vote(self):
        start = Position(.4605, -1.370, math.pi)
        launch = ObstacleBayLaunch(self.bay, start, 'CLOCK')
        launch.update_departure_view(None, gate_pending=True, corridor_clear=False)
        pose = Motion.turn(start, math.radians(119.9), 1).end
        launch.previous = pose
        launch.step(pose, 1., .12, 0.)
        launch.step(pose, 1.1, 0., 0.)
        launch.step(pose, 1.25, 0., 0.)
        self.assertEqual(launch.step(pose, 2.26, 0., 0.)[0], 0.)
        self.assertEqual(launch.phase, 'brake_for_reverse')
        launch.step(pose, 2.28, 0., 0.)
        launch.step(pose, 2.44, 0., 0.)
        speed, steer = launch.step(pose, 2.61, 0., 0.)
        self.assertEqual((speed, steer), (-.10, launch.forward_steer))
        self.assertLess(launch.turned_degrees(Motion(pose, .03, -1, steer).end),
                        launch.turned_degrees(pose))

        # A reverse which makes no progress must stay braked, with the
        # opportunity to resume if the close sign qualifies at rest.
        self.assertEqual(launch.step(pose, 3.62, 0., 0.), (0., 0.))
        self.assertEqual(launch.phase, 'hold')
        launch.update_departure_view(dict(id='middle', departure_at_first_gate=True, departure_lane_m=.8),
                                     gate_pending=False, corridor_clear=False)
        self.assertEqual(launch.phase, 'observing')
        self.assertEqual(launch.pullout_deg, 90)
        self.assertEqual(launch.step(pose, 3.63, 0., 0.)[0], 0.)
        self.assertGreater(launch.step(pose, 3.80, 0., 0.)[0], 0.)

    def test_acquisition_headroom_reaches_the_velocity_loop(self):
        loop = LaneApproachControl(0.,0.)
        for _ in range(90):
            speed, duty = loop.update(.24,0.,.01,0.,'target-model',duty_ceiling=.24,bay_acquisition=True)
        self.assertAlmostEqual(speed,.15)
        self.assertAlmostEqual(duty,.24)
        _, duty = loop.update(.16,0.,.01,0.,'target-model')
        self.assertAlmostEqual(duty,.18)

    def test_initial_bay_effort_is_local_to_departure(self):
        bay = LaneApproachControl(0., 0., bay_acquisition=True)
        usual = LaneApproachControl(0., 0.)
        self.assertAlmostEqual(bay.update(.16, 0., .01, 0., 'target-model', bay_acquisition=True)[1], .1426)
        self.assertAlmostEqual(usual.update(.16, 0., .01, 0., 'target-model')[1], .1026)

    def test_bay_effort_rises_only_during_a_sustained_stall(self):
        loop = LaneApproachControl(0., 0.)
        duties = [loop.update(.16, 0., .01, 0., 'target-model', duty_ceiling=.26,
                              bay_acquisition=True)[1] for _ in range(125)]
        self.assertLessEqual(max(duties[:65]), .24)
        self.assertAlmostEqual(duties[-1], .26)
        _, duty = loop.update(.16, .08, .01, .010, 'target-model', duty_ceiling=.26, bay_acquisition=True)
        self.assertEqual(loop.loop.phase, 'regulate')
        self.assertEqual(loop.bay_still_s, 0.)
        self.assertLessEqual(duty, .26)

    def test_reverse_entry_rest_accepts_low_displacement_with_residual_velocity(self):
        parking = ParkingManeuver(self.bay, 'CLOCK', .4, adaptive_breakaway=True)
        parking.leg, parking.next_leg = 'entry', 'staging'
        samples = [Pose(t=1. + i*.01, x=.001, vx=.055) for i in range(14)]
        self.assertFalse(stationary_otos_window(samples, .99, 1.14))
        limit = parking.displacement_rest_speed_limit
        rest = stationary_otos_window(samples, .99, 1.14, max_reported_speed=limit)
        self.assertTrue(rest)
        self.assertTrue(parking._rest(.055, 0., 1.14, displacement_rest=rest))
        samples[-1].x += .002
        self.assertFalse(stationary_otos_window(samples, .99, 1.14, max_reported_speed=limit))
        parking.leg, parking.next_leg = 'stage_adjust', 'final'
        self.assertFalse(parking._rest(.055, 0., 1.14, displacement_rest=rest))

    def test_staging_brakes_closer_and_entry_effort_is_bounded(self):
        self.assertEqual(race_lane_stop_speed_cap(.075, .9, .05), .15)
        self.assertGreater(race_lane_stop_speed_cap(.115, .9, .05), .15)
        for direction in ('CLOCK', 'COUNTER'):
            parking = ParkingManeuver(self.bay, direction, .4, adaptive_breakaway=True)
            self.assertAlmostEqual(parking._new_controller('entry').last_output, .165)
            self.assertAlmostEqual(parking._new_controller('final').last_output, .12)
            start = Position(parking.stage.x, parking.stage.y+.055, parking.stage.yaw)
            parking._start_staging(start, 1., [])
            self.assertEqual(parking.leg, 'stage_adjust')
            early = parking.motion.at(.055-.033)
            self.assertEqual(parking.tick(early, -.19, 0., 1.10, True, True, [])[0], -.15)
            near = parking.motion.at(.055-.016)
            self.assertEqual(parking.tick(near, -.19, 0., 1.11, True, True, [])[0], 0.)
            self.assertEqual(parking.state, 'parking_settling')

    def test_stalled_final_arc_checks_retrace_before_retrying(self):
        parking = ParkingManeuver(self.bay, 'CLOCK', .4, adaptive_breakaway=True)
        arc = Motion.turn(parking.stage, parking.target.yaw, -1)
        parking._start(arc, 'final', 10., ())
        parking.tick(parking.stage, 0., 0., 10.15, True, True, ())
        midway = arc.at(.05)
        parking.tick(midway, -.08, 20., 10.20, True, True, ())
        for i in range(1, 150):
            t = 10.20+i*.02
            parking.tick(midway, 0., 0., t, True, True, ())
            if parking.next_leg == 'retry_final':
                break
        self.assertEqual(parking.next_leg, 'retry_final')
        self.assertIsNone(parking.motion)
        with patch.object(Bay, 'route_clear', return_value=False):
            parking.tick(midway, 0., 0., t+.40, True, True, ())
            speed, _, reason = parking.tick(midway, 0., 0., t+.50, True, True, ())
            self.assertEqual((speed, reason), (0., 'final_arc_retrace_unqualified'))
        parking.tick(midway, 0., 0., t+.52, True, True, ())
        self.assertEqual(parking.leg, 'final_retrace')
        self.assertEqual(parking.motion.gear, 1)
        self.assertEqual(parking._new_controller('final').launch_duty, .16)

    def test_divider_correction_requires_fresh_agreeing_faces(self):
        track = ParkingDividerCorrection()
        projected = Position(.442, -1.38, math.radians(171.))
        def observe(t, x, *, faces=("bay_left", "bay_right"), delay=.04, yaw=171.):
            track.observe(dict(midpoint=t, pose=(1.5+x, .12, math.radians(yaw)),
                               sigma_m=.012, faces=faces), projected, t+delay)
        observe(5., .415)
        observe(5., .415)
        self.assertEqual(track.offset_x, 0.)
        observe(5.07, .417)
        self.assertAlmostEqual(track.offset_x, -.008)
        observe(5.14, .416, faces=("bay_right",))
        observe(5.21, .417)
        self.assertAlmostEqual(track.offset_x, -.008)
        observe(5.28, .416, delay=.15)
        observe(5.35, .417, yaw=175.)
        observe(5.42, .404)
        observe(5.49, .425)
        self.assertAlmostEqual(track.offset_x, -.008)
        observe(5.56, .416)
        self.assertAlmostEqual(track.offset_x, -.016)
        observe(5.91, .418)
        self.assertAlmostEqual(track.offset_x, -.016)

    def test_parking_pose_matches_sweep_time_and_preserves_otos_expiry(self):
        runner = RobotPerception._parking_final_otos_pose
        maneuver = SimpleNamespace(final_attempt=1, motion=object(),
                                   controller=SimpleNamespace(launch_position=None))
        raw = Pose(t=100., x=.1, y=.1, h=90.)
        shared = SimpleNamespace(otos=raw, anchor_version=2, lock=RLock(), pose_at=Mock(return_value=raw))
        owner = SimpleNamespace(shared=shared, _parking_final_anchor=None, _parking_final_stage_pose=None,
                                _parking_bay_sequence=0)
        mailbox = Mock()
        estimator = SimpleNamespace(bus=SimpleNamespace(bay_pose=mailbox, seed=SimpleNamespace(value=98.)),
                                    field=SimpleNamespace(history=SimpleNamespace(fault_t=0.)))
        runner(owner, estimator, maneuver, 100.01, Pose(t=100., x=.33, y=-1.27, h=90.))
        maneuver.controller.launch_position = 0.
        for i, t in enumerate((100.2, 100.27), 1):
            # The robot has already moved 10 mm since the measured midpoint.
            shared.otos = Pose(t=t+.04, x=.16, y=.1, h=122.)
            shared.pose_at.return_value = Pose(t=t, x=.15, y=.1, h=120.)
            mailbox.take.return_value = (i, dict(midpoint=t, generation=98., pose=(1.857, .23, math.radians(120.)),
                                                 faces=("bay_left", "bay_right"), sigma_m=.012))
            corrected, stamp, applied = runner(owner, estimator, maneuver, t+.045)
        self.assertTrue(applied)
        self.assertAlmostEqual(corrected.x, .382)
        self.assertEqual(corrected.y, -1.27)
        self.assertEqual(corrected.h, 122.)
        self.assertEqual(stamp[:4], (100., .1, .1, 90.))
        mailbox.take.return_value = (2, None)
        self.assertAlmostEqual(runner(owner, estimator, maneuver, 100.32)[0].x, .382)
        self.assertIsNone(runner(owner, estimator, maneuver, 100.37))
        shared.otos = Pose(t=103.51, x=.16, y=.1, h=122.)
        self.assertIsNone(runner(owner, estimator, maneuver, 103.52))

    def test_motion_owner_rejects_bad_otos_or_wrong_command(self):
        view = SimpleNamespace(args=SimpleNamespace(competition_live_obstacles=True),
                               competition_estimator=SimpleNamespace(history=SimpleNamespace(fault_t=0.)))
        command = dict(source="unpark", bay_otos=(1., 2., .1, .2, 0.), target_speed_mps=.24)
        good = Pose(t=2.01, x=.1, y=.2)
        check = MotionView.bay_otos_rejection
        self.assertEqual(check(view, command, good, 2.02), "")
        self.assertEqual(check(view, command, good, 2.09), "bay_live_otos_unusable")
        self.assertEqual(check(view, dict(command, source="navigation"), good, 2.02), "bay_command_out_of_bounds")
        self.assertEqual(check(view, dict(command, target_speed_mps=.30), good, 2.02), "bay_command_out_of_bounds")
        fault = Pose(t=2.01, x=.1, y=.2, otos_status_raw=2)
        self.assertEqual(check(view, command, fault, 2.02), "bay_live_otos_unusable")
        self.assertEqual(check(view, command, Pose(t=2.08, x=.13, y=.2), 2.09), "bay_otos_motion_disagrees")
        self.assertEqual(check(view, dict(command, target_speed_mps=-.10), Pose(t=2.08, x=.1, y=.2), 2.09),
                         "bay_plan_pose_stale")
        view.competition_estimator.history.fault_t = 1.01
        self.assertEqual(check(view, command, good, 2.02), "bay_otos_epoch_fault")

    def test_motion_owner_coasts_on_delayed_forward_plan_then_resumes_or_brakes(self):
        args = SimpleNamespace(competition_live_obstacles=True)
        mailbox = Mock()
        view = MotionView(args, mailbox)
        command = dict(source="unpark", bay_otos=(1., 2., .1, .2, 0.), target_speed_mps=.24,
                       steering_norm=.8, actuation_allowed=True, brake=False, reason="ok")
        frame = dict(issued=2.061, valid_until=2.121, plan_deadline=2.2, reference=None,
                     estimator=(None, None), clearance=None, led=({}, {}), stop_seq=0, command=command)
        view.otos = Pose(t=2.07, x=.11, y=.21, h=5.)
        mailbox.take.return_value = (1, frame)
        with patch("robot_core.motion_process.time.monotonic", return_value=2.08):
            coast = view.drive_command_for_actuation()
            self.assertTrue(coast["localization_coast"])
            self.assertFalse(coast["brake"])
            self.assertEqual(coast["steering_norm"], .8)
            self.assertEqual(view.drive_feedback_pose(view.otos).speed_source, "bay_otos_forward")

        mailbox.take.return_value = (1, None)
        with patch("robot_core.motion_process.time.monotonic", return_value=2.101):
            expired = view.drive_command_for_actuation()
            self.assertTrue(expired["brake"])
            self.assertEqual(expired["steering_tracking_rejection"], "bay_plan_pose_stale")

        frame = dict(frame, command=dict(command, bay_otos=(1., 2.07, .11, .21, 5.)))
        mailbox.take.return_value = (2, frame)
        with patch("robot_core.motion_process.time.monotonic", return_value=2.105):
            resumed = view.drive_command_for_actuation()
            self.assertFalse(resumed.get("localization_coast", False))
            self.assertEqual(resumed["target_speed_mps"], .24)
        with patch("robot_core.motion_process.time.monotonic", return_value=2.122):
            self.assertEqual(view.drive_command_for_actuation()["reason"], "mission_command_expired")

    def test_motion_owner_checks_one_otos_sample_at_clock_read(self):
        requests = (
            dict(source="unpark", bay_otos=(1., 2., .1, .2, 0.), target_speed_mps=.24),
            dict(source="smart_parking", smart_parking=dict(state="parking_final"),
                 parking_final_otos=(1., .1, .2, 0., 2., .1, .2, 0.), target_speed_mps=-.12),
        )
        for request in requests:
            with self.subTest(source=request["source"]):
                mailbox = Mock()
                view = MotionView(SimpleNamespace(competition_live_obstacles=True), mailbox)
                command = dict(request, actuation_allowed=True, brake=False, reason="ok")
                frame = dict(issued=2., valid_until=2.060, reference=None, estimator=(None, None),
                             clearance=None, led=({}, {}), stop_seq=0, command=command)
                mailbox.take.return_value = (1, frame)
                view.otos = Pose(t=2.004, x=.1, y=.2, otos_status_raw=1)

                def clock_with_concurrent_sample():
                    # The next sensor read arrives just after the clock read
                    # but before the guard evaluates its snapshot.
                    view.otos = Pose(t=2.011, x=.101, y=.2, otos_status_raw=1)
                    return 2.010

                with patch("robot_core.motion_process.time.monotonic", side_effect=clock_with_concurrent_sample):
                    allowed = view.drive_command_for_actuation()
                self.assertTrue(allowed["actuation_allowed"], allowed)
                self.assertFalse(allowed["brake"])

                mailbox.take.return_value = (1, None)
                with patch("robot_core.motion_process.time.monotonic", return_value=2.020):
                    self.assertTrue(view.drive_command_for_actuation()["actuation_allowed"])

                view.otos = Pose(t=2.019, x=.101, y=.2, otos_status_raw=2)
                with patch("robot_core.motion_process.time.monotonic", return_value=2.020):
                    rejected = view.drive_command_for_actuation()
                self.assertFalse(rejected["actuation_allowed"])
                self.assertTrue(rejected["brake"])

    def test_map_correction_requires_distinct_coherent_measurements(self):
        launch = ObstacleBayLaunch(self.bay, Position(.46, -1.37, math.pi), "CLOCK")
        local = Position(.33, -1.30, math.pi/2)
        fused = SimpleNamespace(x=.36, y=-1.26, h=93., map_age_s=.04)
        launch.refine_from_map(local, fused, 1.)
        fused.map_age_s = .05
        launch.refine_from_map(local, fused, 1.01)
        self.assertEqual(launch.corrected(local), local)
        fused.map_age_s = .04
        launch.refine_from_map(local, fused, 1.066)
        corrected = launch.corrected(local)
        self.assertAlmostEqual(math.hypot(corrected.x-local.x, corrected.y-local.y), .002)
        self.assertAlmostEqual(math.degrees(corrected.yaw-local.yaw), .35)
        fused.x += .15
        launch.refine_from_map(local, fused, 1.132)
        self.assertEqual(launch.corrected(local), corrected)

    def test_partial_boundary_fit_requires_both_translation_axes(self):
        bay = (1.655,2.,.20)
        pose = (1.959,.13,math.pi)
        x = np.linspace(1.63,2.1,100)
        y = np.linspace(.035,.18,60)
        outer = np.column_stack((x, np.full_like(x,.010)))
        divider = np.column_stack((np.full_like(y,2.012), y))
        self.assertIsNone(fit_visible_bay_pose(outer,pose,bay))
        fit = fit_visible_bay_pose(np.vstack((outer,divider)),pose,bay)
        self.assertAlmostEqual(fit['pose'][0],1.947)
        self.assertAlmostEqual(fit['pose'][1],.120)
        self.assertLess(fit['sigma_m'],.02)

    def test_settled_map_handoff_can_recover_when_otos_disagrees(self):
        launch = ObstacleBayLaunch(self.bay, Position(.46, -1.37, math.pi), "CLOCK")
        local = Position(.28, -1.14, math.radians(78))
        fused = SimpleNamespace(x=.347, y=-1.115, h=91.6, map_age_s=.04)
        self.assertFalse(launch.agrees_with_map(local, fused))
        for i in range(5):
            t = 20.25+i*.065
            fit = (t, (1.847+i*.0002, .385, math.radians(91.6)), 300, 3, 10.)
            self.assertFalse(launch.settled_map_handoff_ready(fit, fused, None, t+.04))
        for i in range(5):
            t = 20.26+i*.065
            fit = (t, (1.847+i*.0002, .385, math.radians(91.6)), 300, 3, 10.)
            self.assertEqual(launch.settled_map_handoff_ready(fit, fused, 20., t+.04), i == 4)
        wrong = (20.60, (1.847, .125, math.radians(91.6)), 300, 3, 10.)
        self.assertFalse(launch.settled_map_handoff_ready(wrong, fused, 20., 20.64))
        self.assertFalse(launch.rest_fits)

    def test_imu_rest_window_restarts_after_motion(self):
        def packet(t, vx=0., yaw=0.):
            return otos_acquisition.Reading(t, t, (0., 0., 0.), (vx, 0., yaw), None)
        samples = [packet(0.), packet(.15), packet(.20, yaw=12.), packet(.25),
                   packet(.45), packet(.56)]
        with patch.object(otos_acquisition, "read", side_effect=samples) as reads:
            with patch.object(otos_acquisition.time, "sleep"):
                otos_acquisition.wait_for_imu_rest(object())
        self.assertEqual(reads.call_count, len(samples))


class CombinedTests(unittest.TestCase):
    def setUp(self):
        self.args = parse_args(['--no-drive-control', '--race-mode', 'obstacle'])
        self.slots = obstacle_slots(self.args)
        self.mailbox = SignMailbox()
        self.pub = SignPublisher(self.mailbox)
        self.locked = []

    def publish(self, now, events, *, generation=100., rgb=True):
        self.pub.sensor('accepted_lidar', now, generation)
        self.pub.sensor('left', now)
        if rgb:
            self.pub.sensor('rgb', now)
        for event in events:
            self.pub.observe(event['slot_id'], event, now)
        self.pub.flush(now)

    def test_release_timing_enables_both_qualified_optimizations(self):
        with patch.dict(os.environ, {}, clear=True):
            env = open_runtime_environment(release_timing=True)
        self.assertEqual(env['CARLTRON_ASYNC_CONTROL_TELEMETRY'], '1')
        self.assertEqual(env['CARLTRON_OPTIMIZED_MAP'], '1')

    def test_combined_legacy_preview_caps_80_to_20_at_one_metre_per_second(self):
        args = parse_args(['--no-drive-control', '--race-mode', 'obstacle'], combined_competition=True)
        for direction, corner in (('CLOCK', 'bottom_to_left'), ('COUNTER', 'bottom_to_right')):
            for exit_lane, expected in (('outer_tight', 1.0), ('outer_pass', .72)):
                path = [dict(distance_m=.08, target_reason=f'corner_{corner}_inner_tight_to_{exit_lane}_blend')]
                cap, _, status = navigation._obstacle_corner_transition_speed_cap(path, args, direction)
                self.assertEqual(cap, expected)
                self.assertEqual(status['max_mps'], expected)
                self.assertEqual(navigation._obstacle_corner_transition_speed_cap(path, self.args, direction)[0], .72)

    def test_combined_obstacle_uses_the_archived_alignment_profile(self):
        with patch.dict(os.environ, {}, clear=True), patch('integrated_localization.MidpointParkingFusion') as fusion:
            for obstacle in (False, True):
                make_worker(1., Pose(), open_layout=not obstacle, obstacle_alignment=obstacle)
                settings = fusion.call_args.kwargs
                self.assertEqual(tuple(settings[name] for name in ('travel_authority', 'planar_drift',
                                                                    'persistent_support')), (obstacle,)*3)

    def test_detected_direction_drives_slot_filter_and_gate_order(self):
        for direction in ('CLOCK', 'COUNTER'):
            plan = CompetitionObstaclePlan(self.mailbox, self.slots, direction, self.locked.append)
            self.assertEqual(len(plan.profile.gates), 12)
            for section in navigation.ORDER_CLOCK:
                self.assertEqual(plan.profile.gates[section, 0] < plan.profile.gates[section, 2],
                                 navigation._gate_order_for_section(section, direction)[0] == 0)
            self.assertEqual(plan.consumer.direction, direction)
            self.assertNotEqual(plan.profile.preceding_stop[('bottom', 0)], plan.profile.preceding_stop[('bottom', 2)])

    def test_locked_straight_sprint_ramps_between_the_mirrored_gates(self):
        for direction in ('CLOCK', 'COUNTER'):
            profile = DiscoverySpeedProfile(navigation, direction, gate_observations=True)
            for section, straight in profile.straights.items():
                heading = math.radians(straight.heading_deg)
                def pose_at(distance):
                    x, y = straight.start_xy
                    return Pose(x=x+distance*math.cos(heading), y=y+distance*math.sin(heading), h=straight.heading_deg)
                result = dict(section=section, primitive=section+'_straight')
                self.assertEqual(profile.gate_speed_cap(result, pose_at(-LIDAR_FROM_AXLE_M)), 1.)
                self.assertAlmostEqual(profile.gate_speed_cap(result, pose_at(.36)), 1.4)
                self.assertEqual(profile.gate_speed_cap(result, pose_at(straight.length_m-FRONT_FROM_AXLE_M)), 1.)
                self.assertEqual(profile.gate_speed_cap(dict(result, primitive='unknown'), pose_at(.36)), 1.)

    def test_lidar_crossing_starts_the_ramp_at_any_yaw_rate(self):
        for direction in ('CLOCK', 'COUNTER'):
            profile = DiscoverySpeedProfile(navigation, direction)
            arc = next(p for p in navigation._primitives(direction) if p.kind=='arc')
            outgoing = navigation._next_section(arc.section, direction)
            straight = profile.straights[outgoing]
            angle = math.radians(straight.heading_deg)

            def at(along, yaw_rate=60., offset=0.):
                x, y = straight.start_xy
                return Pose(x=x+along*math.cos(angle), y=y+along*math.sin(angle),
                            h=straight.heading_deg+offset, vh=yaw_rate)

            turn = dict(section=arc.section, primitive=arc.name)
            following = dict(turn, section=outgoing, primitive=straight.name)
            for heading_offset, yaw_rate in ((0., 0.), (40., 170.), (-25., -120.)):
                gate = -LIDAR_FROM_AXLE_M*math.cos(math.radians(heading_offset))
                self.assertAlmostEqual(profile.gate_speed_cap(turn, at(gate-.001,yaw_rate,heading_offset)), 1.)
                self.assertAlmostEqual(profile.gate_speed_cap(turn, at(gate,yaw_rate,heading_offset)), 1.)
                self.assertAlmostEqual(profile.gate_speed_cap(turn, at(gate+.02,yaw_rate,heading_offset))**2,
                                       1.+2*2.2*.02)
            self.assertAlmostEqual(profile.gate_speed_cap(following, at(.03))**2, 1.+2*2.2*(.03+LIDAR_FROM_AXLE_M))
            self.assertEqual(profile.gate_speed_cap(following, at(.30)), 1.4)

    def test_only_the_four_directed_long_corners_use_1_3(self):
        faster = {(20, 20), (20, 40), (40, 40), (50, 50)}
        lanes = (20, 40, 50, 60, 80)
        for direction in ('CLOCK', 'COUNTER'):
            profile = DiscoverySpeedProfile(navigation, direction)
            for section in navigation.ORDER_CLOCK:
                outgoing = navigation._next_section(section, direction)
                last = navigation._gate_order_for_section(section, direction)[-1]
                first = navigation._gate_order_for_section(outgoing, direction)[0]
                for start, end in ((a, b) for a in lanes for b in lanes):
                    cap, reason = (1.3, 'long_corner') if (start, end) in faster else (1.0, 'standard_corner')
                    decisions = [dict(section=section, gate_idx=last, lane_m=start/100),
                                 dict(section=outgoing, gate_idx=first, lane_m=end/100, obstacle_ids=['pillar'])]
                    arc = dict(primitive='entry_arc', section=section, gate_decisions=decisions)
                    straight = profile.straights[outgoing]
                    heading = math.radians(straight.heading_deg)
                    x, y = straight.start_xy
                    at_gate = Pose(x=x-LIDAR_FROM_AXLE_M*math.cos(heading), y=y-LIDAR_FROM_AXLE_M*math.sin(heading),
                                   h=straight.heading_deg)
                    self.assertAlmostEqual(profile.gate_speed_cap(arc, at_gate), cap)
                    self.assertEqual(arc['obstacle_corner_speed_transition'], f'{start}->{end}')
                    self.assertEqual(arc['obstacle_corner_speed_reason'], reason)
                    decisions[1]['obstacle_ids'] = []
                    self.assertAlmostEqual(profile.gate_speed_cap(arc, at_gate), cap)
                    for side, along in ((section, 1.-FRONT_FROM_AXLE_M), (outgoing, -LIDAR_FROM_AXLE_M)):
                        straight = profile.straights[side]
                        heading = math.radians(straight.heading_deg)
                        x, y = straight.start_xy
                        pose = Pose(x=x+along*math.cos(heading), y=y+along*math.sin(heading), h=straight.heading_deg)
                        self.assertAlmostEqual(profile.gate_speed_cap(
                            dict(primitive=side+'_straight', section=side, gate_decisions=decisions), pose), cap)

    def test_parking_preview_keeps_cruise_until_the_distance_based_lane_stop_ramp(self):
        args = self.args
        args.drive_command_max_speed_mps = 1.4
        args.drivebase_motor_profile = 'current-drive-brake'
        args.navigation_fast_steering = False
        for direction in ('CLOCK', 'COUNTER'):
            shared = SharedTelemetry(360, Pose(), 1., .32)
            shared.unpark['state'] = 'done'
            stop, _, _ = Bay.from_args(args).targets(direction, .4)
            incoming = navigation._previous_section('bottom', direction)
            for index, (active, section, remaining, course_cap, expected) in enumerate((
                    (False, incoming, 1.79, 1.4, 1.4),
                    (True, incoming, 1.74, 1.4, 1.4),
                    (True, incoming, 1.15, 1.0, 1.0),
                    (True, 'bottom', .95, 1.4, race_lane_stop_speed_cap(.95, 1.4, .05)),
                    (True, 'bottom', .40, 1.4, race_lane_stop_speed_cap(.40, 1.4, .05)),
                    (True, 'bottom', .06, 1.4, .15))):
                now = 3.+index*.05
                pose = Pose(t=now, x=stop.x-remaining*math.cos(stop.yaw), y=stop.y,
                            h=math.degrees(stop.yaw))
                local_plan = dict(enabled=True, pose_confidence_ok=True, path=[{}, {}], curvature=3.,
                                  direction=direction, section=section, competition_obstacle_signs=[],
                                  obstacle_gate_speed_trial=True, obstacle_straight_accel=True,
                                  speed_reason='full_gate_lock', speed_cap_mps=course_cap,
                                  smart_parking_alignment=dict(active=active, lane_m=.4,
                                                               remaining_to_stage_m=remaining))
                shared.drive_command_preview.update(t=now-.05, target_speed_mps=1.4)
                with patch.object(shared, '_simple_drive_deadman', return_value=dict(active=True, fresh=True)):
                    command = shared.update_drive_command_preview(local_plan, args, now, pose=pose)
                self.assertAlmostEqual(command['target_speed_mps'], expected)
                self.assertFalse(command['brake'], command)

    def test_checked_bay_join_bypasses_only_the_legacy_departure_timer(self):
        args = self.args
        args.drive_command_max_speed_mps = 1.
        args.navigation_fast_steering = False
        for early, route_mode, base, expected in (
                (True, 'fixed_route', 1., 1.),
                (True, 'recovery_connector', .38, .36),
                (False, 'fixed_route', 1., .36),
                (True, 'fixed_route', .22, .22)):
            shared = SharedTelemetry(360, Pose(), 1., .32)
            shared.unpark.update(state='done',bay_early_cruise=early)
            shared.race_timing.update(run_start_t=1.,navigation_start_t=2.)
            shared.drive_command_preview.update(t=2.19,target_speed_mps=.36)
            plan = dict(enabled=True, pose_confidence_ok=True, path=[{}, {}], section='bottom',
                        local_connector_mode=route_mode, speed_cap_mps=base, speed_reason='discovery_profile')
            with patch.object(shared, '_simple_drive_deadman', return_value=dict(active=True, fresh=True)):
                command = shared.update_drive_command_preview(plan, args, 2.2, pose=Pose(t=2.2))
            self.assertEqual(command['raw_target_speed_mps'], expected, command)

    def test_sprint_respects_discovery_and_existing_lower_speed_limits(self):
        profile = DiscoverySpeedProfile(navigation, 'COUNTER', gate_observations=True)
        straight = profile.straights['bottom']
        pose = Pose(x=straight.start_xy[0]+.36, y=straight.start_xy[1], h=0.)
        result = dict(speed_cap_mps=1.1, speed_reason='full_gate_lock', path=[],
                      pose_confidence_ok=True, route_progress_mutations_allowed=True,
                      section='bottom', primitive='bottom_straight', route_s_m=straight.start_s_m+.36)
        profile.generation = 1.
        for eligible, frozen, extra, expected in (
                (True, None, {}, 0.), (False, (), {}, 1.1), (True, (), {}, 1.4),
                (True, (), {'smart_parking_alignment': dict(active=True)}, 1.4),
                (True, (), {'speed_cap_mps': .75, 'speed_reason': 'full_gate_lock_connector_caution'}, .75),
                (True, (), {'pose_confidence_ok': False}, 1.)):
            sample = dict(result, **extra)
            profile.frozen = frozen
            profile.previous_cap = profile.previous_s = None
            profile.apply(sample, pose, (), (), 1., True, navigating=True, fast_straights=eligible)
            self.assertAlmostEqual(sample['speed_cap_mps'], expected)
            self.assertEqual(bool(sample.get('obstacle_straight_accel')), expected == 1.4)

    def test_missing_sign_worker_holds_obstacle_before_motion(self):
        pose = Pose(t=100.)
        initial = dict(status='locked', race_mode='obstacle', navigation_direction='COUNTER')
        shared = Mock()
        shared.snapshot.return_value = pose, None, pose, 1, 'startup_classifier_parking', initial, {}
        shared.pose_at.return_value = pose
        shared.lock = RLock()
        shared.smart_parking = {'state': 'idle'}
        shared.parking_maneuver = None
        shared.navigation_steering_reference = None
        estimator = Mock()
        estimator.sample.return_value = pose
        estimator.bus.seed.value = 100.
        runtime = Mock(plan=None)
        runtime.sample.return_value = (), False
        self.args.open_release_profile = True
        self.args.navigation_otos_travel_fallback = False
        self.args.free_race_lookahead_layout = True
        owner = SimpleNamespace(args=self.args, shared=shared, _prior_control_start_t=0.,
                                competition_estimator=estimator, obstacle_runtime=runtime,
                                _competition_state=lambda now: {'drive_logic_allowed': True},
                                _refresh_control_runtime_payload=Mock())
        RobotPerception.update_control_preview(owner)
        self.assertEqual(runtime.select.call_args.args[0], 'COUNTER')
        command = shared.update_competition_wait_command.call_args
        self.assertEqual(command.args[0], 'obstacle_sign_inputs_unavailable')
        self.assertTrue(command.kwargs['brake'])

    def test_frozen_map_survives_rgb_loss_but_rejects_an_old_epoch(self):
        plan = CompetitionObstaclePlan(self.mailbox, self.slots, 'CLOCK', self.locked.append)
        event = dict(slot_id='top_40_100', colour='green', height=50, presence=True, slot=True,
                     lidar_confirmed=False)
        self.publish(101., [event])
        signs, ready = plan.sample(100., 101., self.args)
        self.assertTrue(ready)
        self.assertEqual([(sign['id'], sign['color']) for sign in signs], [('top_40_100', 'RED')])
        self.publish(101.315, [], rgb=False)
        self.assertFalse(plan.sample(100., 101.315, self.args)[1])

        self.publish(101.38, [])
        self.assertTrue(plan.sample(100., 101.38, self.args)[1])
        plan.profile.generation = 100.
        plan.profile.crossed.update(plan.profile.gates)
        result = dict(route_s_m=.4, speed_cap_mps=1.1, full_gate_lock=True, pose_confidence_ok=True,
                      route_progress_mutations_allowed=True)
        plan.apply(result, Pose(), navigating=True)
        self.assertEqual(self.locked, [100.])
        self.publish(101.70, [], rgb=False)
        self.assertEqual(plan.sample(100., 101.70, self.args), (signs, True))
        self.assertEqual(plan.sample(101.6, 101.70, self.args), ((), False))

    def test_stale_sign_snapshot_can_approach_but_cannot_pass_an_unresolved_gate(self):
        plan = CompetitionObstaclePlan(self.mailbox, self.slots, 'CLOCK', self.locked.append)
        self.publish(101., [])
        self.assertTrue(plan.sample(100., 101.20, self.args)[1])
        self.publish(101.32, [], rgb=False)
        self.assertFalse(plan.sample(100., 101.32, self.args)[1])
        self.assertEqual(plan.consumer.failure, 'stale_rgb')
        self.assertTrue(plan.continuation_ready(100., 101.32))
        self.assertFalse(plan.continuation_ready(100., 101.51))
        self.assertFalse(plan.continuation_ready(100.01, 101.32))
        for cap in (.65, 0.):
            result = dict(route_s_m=.4, speed_cap_mps=1., full_gate_lock=False,
                          pose_confidence_ok=True, route_progress_mutations_allowed=True)
            with patch.object(plan.profile, 'caution', return_value=(cap, ('top', 0))):
                plan.apply(result, Pose(), navigating=True, continuing=True)
            self.assertEqual(result['speed_cap_mps'], cap)
            self.assertEqual(result.get('hold', False), cap == 0.)
        self.assertEqual(self.locked, [])

    def test_locked_straight_gap_can_coast_with_checked_steering_until_recovery(self):
        rejected = dict(steering_tracking='pose_unqualified',
                        steering_tracking_rejection='Fusion covariance exceeds pilot bound')
        view = SimpleNamespace(last_gap_steering=(10., dict(steering_norm=.011, steering_deg=.44,
                                    steering_tracking_map_age_s=.195)),
                               competition_estimator=SimpleNamespace(error=None, snapshot={
                                   'translation_quality': {'state':'bridging','reasons':[]}}),
                               otos_gap_at=10.005,
                               otos=Pose(t=10.009, vh=4.),
                               _otos_travel_clearance=Mock(return_value={'steering_tracking_near_field_reason':'clear'}))
        command = dict(target_speed_mps=.7)
        update = MotionView.coast_after_otos_gap(view, 10.020, command, rejected)
        self.assertEqual(update['steering_tracking'], 'otos_gap_coast')
        self.assertEqual(update['steering_norm'], .011)
        self.assertIs(MotionView.coast_after_otos_gap(view, 10.063, command, rejected), rejected)
        view._otos_travel_clearance.return_value = {'steering_tracking_near_field_reason':'hard_returns'}
        self.assertIs(MotionView.coast_after_otos_gap(view, 10.020, command, rejected), rejected)

    def test_middle_lidar_clears_weak_end_but_its_own_colour_is_still_required(self):
        plan = CompetitionObstaclePlan(self.mailbox, self.slots, 'CLOCK', self.locked.append)
        end = dict(slot_id='top_40_0', presence=True, slot=True, lidar_confirmed=False)
        middle = dict(end, slot_id='top_60_50', lidar_confirmed=True)
        self.publish(101., [end, middle])
        signs, ready = plan.sample(100., 101., self.args)
        self.assertTrue(ready)
        self.assertEqual(signs, ())
        self.assertEqual(plan.profile.resolved_gates(signs, plan.consumer.pending), {('top', 0), ('top', 2)})

        self.publish(101.1, [dict(middle, colour='red', height=100)])
        signs, _ = plan.sample(100., 101.1, self.args)
        self.assertEqual(plan.profile.resolved_gates(signs, plan.consumer.pending),
                         {('top', i) for i in range(3)})

        self.publish(101.2, [dict(end, lidar_confirmed=True)])
        signs, _ = plan.sample(100., 101.2, self.args)
        self.assertEqual(plan.profile.resolved_gates(signs, plan.consumer.pending), set())

        self.publish(101.3, [dict(end, reset=True)])
        signs, _ = plan.sample(100., 101.3, self.args)
        self.assertEqual(plan.profile.resolved_gates(signs, plan.consumer.pending),
                         {('top', i) for i in range(3)})

    def test_first_end_clears_middle_but_leaves_the_opposite_end_unresolved(self):
        plan = CompetitionObstaclePlan(self.mailbox, self.slots, 'CLOCK', self.locked.append)
        end = dict(slot_id='left_40_0', presence=True, slot=True, lidar_confirmed=False,
                   colour='green', height=50)
        self.publish(101., [end])
        signs, ready = plan.sample(100., 101., self.args)
        self.assertTrue(ready)
        self.assertEqual(signs[0]['color'], 'RED')
        self.assertEqual(plan.profile.resolved_gates(signs, plan.consumer.pending), {('left', 0), ('left', 1)})

    def test_empty_gate_needs_both_rows_and_a_passed_confirmed_surprise(self):
        plan = CompetitionObstaclePlan(self.mailbox, self.slots, 'CLOCK', self.locked.append)
        short = dict(slot_id='left_40_0', presence=True, slot=True, lidar_confirmed=False,
                     colour='green', height=50)
        self.publish(101., [short])
        targets = ['right_40_0','right_60_0']
        for i in range(3):
            now = 101.05+i*.065
            self.publish(now, [])
            self.pub.sightlines(targets, (0,1), {}, {0,1} if i>=1 else {0}, now)
        plan.sample(100.,now,self.args)
        self.assertEqual(plan.consumer.empty_gates, frozenset())
        now += .065
        self.publish(now, [])
        self.pub.sightlines(targets,(0,1),{},{0,1},now)
        signs,_ = plan.sample(100.,now,self.args)
        self.assertEqual(plan.consumer.empty_gates, {('right',0)})
        complete = lambda: plan.profile.resolved_gates(signs,plan.consumer.pending,plan.consumer.empty_gates)
        self.assertNotIn(('right',0),complete())
        plan.profile.crossed.add(('left',0))
        self.assertIn(('right',0),complete())
        self.publish(now+.01,[dict(short,colour=None,height=None,lidar_confirmed=True)])
        signs,_ = plan.sample(100.,now+.01,self.args)
        self.assertNotIn(('right',0),complete())

    def test_depth_and_lidar_can_clear_both_seats_before_the_short_sign_is_known(self):
        plan = CompetitionObstaclePlan(self.mailbox, self.slots, 'COUNTER', self.locked.append)
        targets = ['right_40_0', 'right_60_0', 'right_40_100', 'right_60_100']
        for i in range(7):
            now = 101. + i*.050
            self.publish(now, [])
            self.pub.sightlines(targets, (0, 1, 2, 3), {}, {0, 1, 2, 3}, now)
            self.pub.depth_sightline(targets[0], 5, 0, now)
            self.pub.depth_sightline(targets[1], 0 if i < 4 else 6, 0, now)
            self.pub.depth_sightline(targets[2], 8, 0, now)
            self.pub.depth_sightline(targets[3], 12, 4, now)
            signs, ready = plan.sample(100., now, self.args)
            self.assertTrue(ready)
            complete = plan.profile.resolved_gates(signs, plan.consumer.pending, plan.clear_gates,
                                                   plan.verified_empty_gates)
            self.assertNotIn(('right', 2), complete)
            self.assertEqual(('right', 0) in complete, i == 6)

        # A section whose only sign is a short sign at the last gate must
        # keep the gate unresolved until the actual sign is classified.
        short = dict(slot_id=targets[3], presence=True, slot=True, lidar_confirmed=False,
                     colour='green', height=50)
        self.publish(now+.01, [short])
        signs, ready = plan.sample(100., now+.01, self.args)
        self.assertTrue(ready)
        self.assertEqual([sign['sign_height_mm'] for sign in signs], [50])
        self.assertIn(('right', 2), plan.profile.resolved_gates(signs, plan.consumer.pending,
                                                              verified_empty_gates=plan.verified_empty_gates))
        self.pub.depth_sightline(targets[1], 0, 5, now+.02)
        plan.sample(100., now+.02, self.args)
        self.assertNotIn(('right', 0), plan.verified_empty_gates)
        self.publish(now+.08, [], generation=now+.06)
        plan.sample(now+.06, now+.08, self.args)
        self.assertEqual(plan.verified_empty_gates, frozenset())

    def test_depth_can_recheck_only_tentative_depth_only_seat(self):
        tentative, lidar, qualified = 'top_40_100', 'top_60_100', 'left_40_0'
        self.publish(101., [
            dict(slot_id=tentative, presence=True, slot=True),
            dict(slot_id=lidar, presence=True, slot=True, lidar_confirmed=True),
            dict(slot_id=qualified, presence=True, slot=True, colour='green', height=50),
        ])
        self.pub.clear_slots.update((tentative, lidar, qualified))
        for i in range(3):
            now = 101.05+i*.05
            for slot in (tentative, lidar, qualified):
                self.pub.depth_sightline(slot, 3, 0, now)
        self.assertEqual(self.pub.depth_clear_slots, {tentative})
        self.assertEqual(set(self.pub.signs), {lidar, qualified})
        self.pub.depth_sightline(tentative, 3, 3, 101.21)
        self.assertFalse(self.pub.depth_clear_slots)

    def test_short_rgb_background_requires_observable_mat_and_rejects_coloured_objects(self):
        image = np.full((len(HEIGHTS), len(SWEEP_OFFSETS), 3), [158, 132, 160], dtype=np.uint8)
        valid = np.ones(image.shape[:2], dtype=bool)
        self.assertEqual(background_support(image, valid), 2)
        valid[:, len(SWEEP_OFFSETS)//2] = False
        self.assertEqual(background_support(image, valid), 0)
        valid.fill(True)
        image[:, abs(SWEEP_OFFSETS) < .024] = [224, 29, 24]
        self.assertLessEqual(background_support(image, valid), 0)
        image.fill(255)
        self.assertEqual(background_support(image, valid), 0)

    def test_lower_background_band_remains_partial(self):
        image = np.full((len(HEIGHTS), len(SWEEP_OFFSETS), 3), [158, 132, 160], dtype=np.uint8)
        valid = np.ones(image.shape[:2], dtype=bool)
        image[4:, abs(SWEEP_OFFSETS) <= .061] = [31, 26, 29]
        image[3, abs(SWEEP_OFFSETS) <= .061] = [47, 42, 44]
        self.assertEqual(background_support(image, valid, allow_lower_band=True), 0)
        image[3, :] = image[2, :]
        image[0, len(SWEEP_OFFSETS)//2] = [31, 26, 29]
        self.assertEqual(background_support(image, valid), 0)
        self.assertEqual(background_support(image, valid, allow_lower_band=True), 1)
        image[:5, abs(SWEEP_OFFSETS) < .024] = [224, 29, 24]
        self.assertLessEqual(background_support(image, valid, allow_lower_band=True), 0)

    def test_short_rgb_partial_clearance_needs_fresh_depth_and_can_be_revoked(self):
        target = 'top_40_100'
        self.publish(101., [])
        for i in range(6):
            now = 101.+i*.052
            self.pub.sightlines([target], (0,), {}, {0}, now)
            self.pub.short_rgb_vote(target, 1, now)
        self.assertNotIn(target, self.pub.rgb_clear_slots)
        for i in range(3):
            now = 101.36+i*.052
            self.pub.sightlines([target], (0,), {}, {0}, now)
            self.pub.short_depth_corroboration(target, True, False, now)
            self.pub.short_rgb_vote(target, 1, now)
        self.assertIn(target, self.pub.rgb_clear_slots)
        self.pub.short_depth_corroboration(target, False, True, now+.01)
        self.assertNotIn(target, self.pub.rgb_clear_slots)

    def test_floor_witness_requires_repeated_coverage_and_conflict_restarts_the_votes(self):
        target = 'top_40_100'
        publisher = FloorClearancePublisher(self.mailbox)
        publisher.sensor('accepted_lidar', 100., generation=100.)
        for instant in (100., 100.05, 100.10):
            publisher.sightlines([target], (0,), {}, {0}, instant)
        for instant in (100.3, 100.36, 100.42):
            publisher.measured_floor(target, FLOOR_PLACEMENT_MASK, instant)
        self.assertNotIn(target, publisher.depth_clearance())

        split = FLOOR_PLACEMENT_MASK ^ 1
        for instant, mask in ((100.5, split), (100.55, split), (100.6, FLOOR_PLACEMENT_MASK)):
            publisher.sightlines([target], (0,), {}, {0}, instant)
            publisher.measured_floor(target, mask, instant)
        self.assertNotIn(target, publisher.depth_clearance())
        publisher.measured_floor(target, 1, 100.65)
        self.assertIn(target, publisher.depth_clearance())

        publisher.short_depth_corroboration(target, False, True, 100.66)
        self.assertNotIn(target, publisher.depth_clearance())
        publisher.measured_floor(target, FLOOR_PLACEMENT_MASK, 100.67)
        self.assertNotIn(target, publisher.depth_clearance())
        publisher.sensor('accepted_lidar', 101., generation=101.)
        self.assertFalse(publisher.floor_samples)

    def test_volume_witness_requires_a_valid_return_beyond_the_box(self):
        axial = np.full((100, 100), 1.04)
        valid = np.ones_like(axial, dtype=bool)
        angle = np.linspace((.016-LENS_HEIGHT)/.7, (.036-LENS_HEIGHT)/.7, 100)[:, None]
        frame = SimpleNamespace(origin=np.zeros(2), heading=0., axial=axial, valid=valid,
                                vertical=np.broadcast_to(angle, axial.shape), height=np.full_like(axial, .04))
        target = np.array([.70, .0])
        self.assertEqual(seat_volume_mask(frame,target), FLOOR_PLACEMENT_MASK)
        axial.fill(.66)
        self.assertEqual(seat_volume_mask(frame,target), 0)
        axial.fill(1.04)
        valid.fill(False)
        self.assertEqual(seat_volume_mask(frame,target), 0)

    def test_pullout_sign_uses_order_geometry_and_passing_colour(self):
        plan = CompetitionObstaclePlan(self.mailbox, self.slots, 'CLOCK', self.locked.append)
        end = dict(slot_id='bottom_60_0', presence=True, slot=True, lidar_confirmed=True,
                   colour='green', height=100)
        far = dict(end, slot_id='bottom_60_100', colour='red')
        self.publish(101., [far])
        plan.sample(100., 101., self.args)
        self.assertIsNone(plan.first_departure_sign(.46))
        self.publish(101.1, [end])
        plan.sample(100., 101.1, self.args)
        self.assertEqual(plan.first_departure_sign(.46)['id'], end['slot_id'])
        self.assertAlmostEqual(plan.first_departure_sign(.46)['departure_lane_m'], .4)
        self.assertFalse(plan.first_departure_sign(.46)['departure_at_first_gate'])

        self.publish(101.2, [dict(end, slot_id='bottom_60_50', colour='red')], generation=101.15)
        plan.sample(101.15, 101.2, self.args)
        self.assertEqual(plan.first_departure_sign(.46)['color'], 'RED')
        self.assertAlmostEqual(plan.first_departure_sign(.46)['departure_lane_m'], .8)
        self.assertTrue(plan.first_departure_sign(.46)['departure_at_first_gate'])

    def test_bay_first_sign_uses_lidar_and_rgb_even_when_depth_frames_are_missing(self):
        cases = (('COUNTER', .195, 'bottom_60_100', 'green'),
                 ('CLOCK', .4605, 'bottom_60_50', 'red'))
        for direction, axle, slot, colour in cases:
            with self.subTest(direction=direction):
                plan = CompetitionObstaclePlan(self.mailbox, self.slots, direction, self.locked.append)
                now = 110. if direction == 'COUNTER' else 111.
                self.pub.sensor('accepted_lidar', now, now-.05)
                self.pub.sensor('rgb', now)
                event = dict(presence=True, slot=True, lidar_confirmed=True, height=None, colour=None)
                self.pub.observe(slot, event, now)
                self.assertTrue(plan.sample(now-.05, now, self.args, bay_departure=True)[1])
                self.assertIsNone(plan.first_departure_sign(axle))
                self.assertTrue(plan.departure_gate_pending)
                self.pub.observe(slot, dict(event, colour=colour), now)
                self.assertTrue(plan.sample(now-.05, now, self.args, bay_departure=True)[1])
                sign = plan.first_departure_sign(axle)
                self.assertEqual((sign['id'], sign['sign_height_mm'], sign['color']),
                                 (slot, 100, colour.upper()))
                self.assertEqual(sign['color_trust_reason'], 'first_departure_sign')
                self.assertTrue(sign['departure_at_first_gate'])
                self.assertAlmostEqual(sign['departure_lane_m'], .8)
                self.assertFalse(plan.sample(now-.05, now, self.args)[1])
                self.pub.sensor('left', now+.065)
                self.pub.flush(now+.065)
                self.assertEqual(plan.sample(now-.05, now+.065, self.args)[0][0]['id'], slot)
                self.assertEqual(plan.sample(now, now+.065, self.args), ((), False))

    def test_clockwise_far_gate_can_be_first_by_middle_gate_exclusion(self):
        plan = CompetitionObstaclePlan(self.mailbox, self.slots, 'CLOCK', self.locked.append)
        event = dict(slot_id='bottom_60_0', presence=True, slot=True, lidar_confirmed=True,
                     colour='green', height=None)
        self.publish(101., [event])
        plan.sample(100., 101., self.args, bay_departure=True)
        sign = plan.first_departure_sign(.4605)
        self.assertEqual(sign['id'], event['slot_id'])
        self.assertEqual(sign['sign_height_mm'], 100)
        self.assertFalse(sign['departure_at_first_gate'])
        self.assertIsNone(plan.first_departure_sign(-.60))
        self.publish(101.1, [dict(event, slot_id='bottom_60_50')], generation=101.08)
        self.publish(101.2, [event], generation=101.08)
        plan.sample(101.08, 101.2, self.args, bay_departure=True)
        self.assertIsNone(plan.first_departure_sign(.4605))
        self.assertTrue(plan.departure_gate_pending)

    def test_corner_and_last_gate_observation_use_mirrored_lidar_planes(self):
        for direction in ('CLOCK', 'COUNTER'):
            plan = CompetitionObstaclePlan(self.mailbox, self.slots, direction, self.locked.append)
            profile = plan.profile
            for kind in ('corner', 'section'):
                _, plane, (x, y), heading, keys = next(
                    stop for stop in profile.observation_stops if stop[0] == kind and stop[-1][0][0] == 'top')
                heading_rad = math.radians(heading)
                nx, ny = math.cos(heading_rad), math.sin(heading_rad)
                complete = set(profile.gates).difference(keys)

                def approach(distance, now, speed=0., healthy=True):
                    along = .08-.0975-distance
                    pose = Pose(t=now, x=x+along*nx, y=y+along*ny, h=heading, vx=speed*nx, vy=speed*ny)
                    return profile.gate_observation_cap((plane+along) % navigation.REF_LAP_LENGTH_M,
                                                        pose, complete, now, healthy)

                self.assertEqual(approach(.50, 1.)[0], 1.)
                self.assertLess(approach(.26, 1.1)[0], .80)
                self.assertEqual(approach(.028, 1.15), (.15, keys[0]))
                self.assertEqual(approach(0., 1.2, speed=.12), (0., keys[0]))
                self.assertEqual(approach(0., 1.3)[0], 0.)
                self.assertEqual(approach(0., 1.79)[0], 0.)
                self.assertEqual(approach(0., 1.82, healthy=False)[0], 0.)
                self.assertEqual(approach(0., 1.83)[0], .15 if kind == 'corner' else .22)
                if kind == 'section':
                    self.assertEqual(approach(-.67, 1.84), (0., keys[0]))
                complete.update(keys)
                self.assertEqual(approach(0., 1.85), (1., None))

    def test_unresolved_corner_exit_uses_outline_then_requests_reverse(self):
        plan = CompetitionObstaclePlan(self.mailbox, self.slots, 'COUNTER', self.locked.append)
        profile = plan.profile
        gate = ('top', 2)
        profile.observation_creep.add(('corner', 'top'))
        complete = set(profile.gates)-{gate}
        oblique = Pose(x=.9069, y=.9792, h=93.23)
        station = navigation._project_to_direction(oblique.x, oblique.y, oblique.h, 'COUNTER').s_m
        self.assertAlmostEqual(profile.gate_outline_gap(oblique, gate), .332, places=3)
        self.assertEqual(profile.gate_observation_cap(station, oblique, complete, 1., True), (.15, gate))
        close = Pose(x=.85, y=1., h=180.)
        station = navigation._project_to_direction(close.x, close.y, close.h, 'COUNTER').s_m
        self.assertEqual(profile.gate_observation_cap(station, close, complete, 2., True), (0., gate))

    def test_rolling_observation_holds_when_evidence_expires(self):
        profile = DiscoverySpeedProfile(navigation, 'COUNTER', gate_observations=True, rolling_observation=True)
        gate = ('top', 2)
        complete = set(profile.gates) - {gate}
        position = Pose(x=1.1066, y=.482, h=101.36, vy=.15)
        station = navigation._project_to_direction(position.x, position.y, position.h, 'COUNTER').s_m
        cap, target = profile.gate_observation_cap(station, position, complete, 1., True, rolling_gates={gate})
        self.assertAlmostEqual(cap, .35, places=2)
        self.assertEqual(target, gate)
        self.assertEqual(profile.rolling_gate, ('corner', gate))
        # A reference projection crossing does not clear a physical gate.
        profile.crossed.add(gate)
        self.assertEqual(profile.gate_observation_cap(station, position, complete, 1.1, False), (0., gate))
        self.assertFalse(profile.observation_creep)
        complete.add(gate)
        self.assertEqual(profile.gate_observation_cap(station, position, complete, 1.2, True), (1., None))
        self.assertIsNone(profile.rolling_gate)

    def test_rolling_observation_stops_before_unresolved_outline_limit(self):
        profile = DiscoverySpeedProfile(navigation, 'COUNTER', gate_observations=True, rolling_observation=True)
        gate = ('top', 2)
        complete = set(profile.gates) - {gate}
        start = Pose(x=1.1066, y=.482, h=101.36, vy=.15)
        station = navigation._project_to_direction(start.x, start.y, start.h, 'COUNTER').s_m
        self.assertGreater(profile.gate_observation_cap(station, start, complete, 1., True,
                                                       rolling_gates={gate})[0], 0.)
        near = Pose(x=.895, y=1., h=180., vx=-.35)
        near_station = navigation._project_to_direction(near.x, near.y, near.h, 'COUNTER').s_m
        self.assertAlmostEqual(profile.gate_outline_gap(near, gate), .1982, places=4)
        self.assertEqual(profile.gate_observation_cap(near_station, near, complete, 1.5, True,
                                                      rolling_gates={gate}), (0., gate))

    def test_confirmed_occupied_gate_uses_existing_observation_hold(self):
        profile = DiscoverySpeedProfile(navigation, 'COUNTER', gate_observations=True, rolling_observation=True)
        gate = ('top', 2)
        pose = Pose(x=1.1066, y=.482, h=101.36)
        station = navigation._project_to_direction(pose.x, pose.y, pose.h, 'COUNTER').s_m
        pending = [dict(section='top', x=.5, y=1.1, confirmed_occupancy=True)]
        verified = set(profile.gates) - {gate}
        self.assertEqual(profile.caution(station, pose, (), pending, {gate}, verified_empty_gates=verified,
                                         now=1., healthy=True, rolling_pose=True), (0., gate))
        self.assertIsNone(profile.rolling_gate)

    def test_rolling_preview_prepares_a_corner_without_accepting_occupancy_or_creating_clearance(self):
        profile = DiscoverySpeedProfile(navigation, 'COUNTER', gate_observations=True,
                                        rolling_observation=True, rolling_preview=True)
        gate = ('top', 2)
        pose = Pose(x=1.14, y=-.28, h=90., vy=.5)
        station = navigation._project_to_direction(pose.x,pose.y,pose.h,'COUNTER').s_m
        verified = set(profile.gates) - {gate}
        cap, target = profile.caution(station, pose, (), (), {gate}, verified_empty_gates=verified,
                                      now=1., healthy=True, rolling_pose=True)
        self.assertLess(cap, 1.)
        self.assertEqual(profile.observation_reason, 'discovery_rolling_preview')
        self.assertIsNone(target)
        self.assertIsNone(profile.rolling_gate)
        pending = [dict(section='top', x=.5, y=1.1, confirmed_occupancy=True)]
        for qualified, evidence in ((False,()), (True,pending)):
            self.assertEqual(profile.caution(station, pose, (), evidence, {gate}, verified_empty_gates=verified,
                                              now=1.1, healthy=qualified, rolling_pose=True), (1.,None))

    def test_discovery_reverse_stops_on_lost_rear_evidence_and_does_not_repeat(self):
        pose = Pose(t=101., x=.9, y=.975, h=90.)
        shared = SharedTelemetry(360, Pose(), 1., .32)
        shared._simple_drive_deadman = lambda now: dict(fresh=True, active=True)
        args = parse_args([])
        plan = dict(enabled=True, direction="COUNTER", hold=True, hold_reason="discovery_close_sign",
                    pose_confidence_ok=True, discovery_exit_gate=("top", 2), discovery_exit_reverse_requested=True)
        tick = lambda now: shared.update_planner_blocked_recovery_command(pose, plan, args, now)
        self.assertIsNone(tick(101.))
        self.assertIsNone(tick(101.51))
        self.assertEqual(shared.planner_blocked_recovery_snapshot()['state'], 'blocked_wait')

        # A scan fan through the swept reverse width, followed by a missing scan.
        local_x = -.6
        far = -args.robot_rear_overhang_m-.16-.055
        local_y = np.linspace(-.095, .095, 30)*(local_x-args.lidar_offset_x)/(far-args.lidar_offset_x)
        local_points = np.column_stack((np.full(len(local_y), local_x)-args.lidar_offset_x,
                                        local_y-args.lidar_offset_y))
        angle = math.radians(args.lidar_offset_h)
        rc, rs = math.cos(angle), math.sin(angle)
        scanner_points = local_points @ np.array([[rc, -rs], [rs, rc]])
        shared.scan = ScanSnapshot(t=101.54, points_lidar=scanner_points)
        self.assertIsNone(tick(101.54))
        self.assertEqual(tick(101.57)['target_speed_mps'], -.12)
        stopped = tick(101.72)
        self.assertTrue(stopped['brake'])
        self.assertEqual(stopped['reason'], 'discovery_reverse_rear_guard')
        shared.scan = ScanSnapshot(t=102.30, points_lidar=scanner_points)
        self.assertIsNone(tick(102.30))
        self.assertNotEqual(shared.planner_blocked_recovery_snapshot()['state'], 'reversing')

    def test_short_first_sign_can_clear_its_own_last_gate_at_the_observation_line(self):
        plan = CompetitionObstaclePlan(self.mailbox, self.slots, 'CLOCK', self.locked.append)
        short = dict(slot_id='left_40_0', presence=True, slot=True,
                     lidar_confirmed=False, colour='green', height=50)
        self.publish(101., [short])
        signs, ready = plan.sample(100., 101., self.args)
        self.assertTrue(ready)
        self.assertEqual(plan.profile.resolved_gates(signs, (), {('left', 2), ('top', 2)}),
                         {('left', 0), ('left', 1), ('left', 2)})
        pending = [dict(section='left', x=-1.1, y=.5, confirmed_occupancy=True)]
        self.assertNotIn(('left', 2), plan.profile.resolved_gates(signs, pending, {('left', 2)}))

    @unittest.skipUnless(os.environ.get('CARLTRON_OBSTACLE_DECISIONS'), 'Provide the saved decisions to exercise field input')
    def test_recorded_decisions_reach_the_frozen_route(self):
        source = Path(os.environ['CARLTRON_OBSTACLE_DECISIONS'])
        events = sorted((json.loads(row) for row in source.read_text(encoding='utf-8').splitlines()),
                        key=lambda row: row['published_s'])
        plan = CompetitionObstaclePlan(self.mailbox, self.slots, 'CLOCK', self.locked.append)
        offset = 101. - events[0]['published_s']
        for row in events:
            now = row['published_s'] + offset
            self.publish(now, [row])
            self.assertTrue(plan.sample(100., now, self.args)[1])
        self.assertEqual(len(plan.signs), 8)
        for i in range(math.ceil(navigation.REF_LAP_LENGTH_M/.08)+2):
            route_s = (i*.08-.04) % navigation.REF_LAP_LENGTH_M
            navigation_frame = dict(route_s_m=route_s, speed_cap_mps=1.1,
                                    full_gate_lock=True, pose_confidence_ok=True,
                                    route_progress_mutations_allowed=True)
            plan.apply(navigation_frame, Pose(), navigating=True)
        self.assertEqual(self.locked, [100.])
        self.assertEqual(len(plan.profile.frozen), 8)
        self.assertEqual(plan.sample(100., now+1., self.args), (plan.profile.frozen, True))


if __name__ == '__main__':
    unittest.main()
