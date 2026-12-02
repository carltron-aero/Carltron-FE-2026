"""Exercise competition planner, command gating and parking against a simulated vehicle."""

from pathlib import Path
from contextlib import nullcontext
from dataclasses import replace
import math
import os
import sys
import threading
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "prod"))
from robot_core.competition_parking import Bay, BayDeparture, Motion, ParkingManeuver, Position, RADII, StagingPath, stationary_otos_window, wrap
from robot_core.parking_control import ParkingDutyController, approach_speed_cap, staging_speed_cap, target_model_duty
from robot_core.navigation_global import _curvature_to_point, _lookahead_point, reset_competition_navigation
from robot_core.navigation_steering import SteeringPath, SteeringReference, offset_course_corner_speed_cap
from robot_core.optical_veto import OpticalVeto, veto_command
from robot_core.perception import (CameraColorAnalyzer, detect_obstacle_slots, LidarDriftCorrector, LidarPoseEstimate, LidarScanInput, Pose, RobotPerception,
                                   ScanSnapshot, SharedTelemetry, WallObservation, lidar_receipt_near_field,
                                   _planner_recovery_polygon_rect_distance, local_to_display_pose, obstacle_slots, parse_args)


def simulated_adapter_modules(node=object):
    return {
        "gpiod": ModuleType("gpiod"), "qwiic_otos": ModuleType("qwiic_otos"), "rclpy": ModuleType("rclpy"),
        "rclpy.executors": SimpleNamespace(SingleThreadedExecutor=object),
        "rclpy.node": SimpleNamespace(Node=node),
        "rclpy.qos": SimpleNamespace(HistoryPolicy=SimpleNamespace(KEEP_LAST=0), QoSProfile=lambda **kwargs: kwargs,
                                     ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=0)),
        "sensor_msgs.msg": SimpleNamespace(LaserScan=object),
    }


class ParkingSimulation(unittest.TestCase):
    def test_official_start_authority_and_actuator_share_button_and_sensor_expiry(self):
        import multiprocessing
        from robot_core.command_authority import AuthorityChannel, Evaluator
        from robot_core.motion_process import LatestPacket, MotionView, measurement_imports
        with patch.dict(sys.modules, simulated_adapter_modules()):
            from perception_web_test import PhysicalDeadmanThread
        with patch('sys.platform', 'linux'):
            args = parse_args(['--official-run', '--direct-competition-control'])
        self.assertTrue(all((args.direct_lidar, args.independent_localization, args.navigation_fast_steering,
                             args.native_map_clock, args.motion_process)))
        self.assertFalse(args.lab_virtual_obstacles)
        self.assertEqual((args.drive_control_rate, args.drivebase_motor_profile, args.drivebase_speed_controller),
                         (100., 'current-drive-brake', 'target-model'))
        measurement_imports()
        channel = AuthorityChannel('process', None, field=True, direct=True, poll=True, physical_start=True)
        shared = SharedTelemetry(100, Pose(), 1.)
        gpio = PhysicalDeadmanThread(args, SimpleNamespace(shared=shared, update_drive_deadman=Mock()))
        gpio.motion_permission = channel.physical_permission
        evaluator = Evaluator(args, channel)
        box = LatestPacket(multiprocessing.get_context('spawn'), 65536)
        actuator = MotionView(args, box)
        actuator.direct_authority = channel
        actuator.competition_estimator.sample = Mock(return_value=SimpleNamespace(otos_travel_mode=''))
        now = 100.
        cmd = dict(t=now, enabled=True, preview_only=True, reason='ok', source='smart_parking',
                   target_speed_mps=.12, steering_norm=0., brake=False)
        channel.plan_input.put((cmd, None, 0, None, {}, {}))
        channel.motion_input.put((now, 0.))
        with patch('time.monotonic', side_effect=lambda: now):
            for pressed in (True, False, True):
                gpio._post(gpio.start_button.observe(pressed))
                self.assertFalse(evaluator.frame()['command']['actuation_allowed'])
                self.assertEqual(actuator.veto_reason(now), 'physical_start_permission')
            gpio._post(gpio.start_button.observe(True))
            grant = evaluator.frame()
            self.assertTrue(grant['command']['actuation_allowed'], grant['command'])
            self.assertLessEqual(grant['valid_until'], now+.06)
            box.put(grant)
            self.assertTrue(actuator.drive_command_for_actuation()['actuation_allowed'])
            gpio._post(False, reason='gpio_error')
            self.assertEqual(actuator.drive_command_for_actuation()['reason'], 'physical_start_permission')
            gpio._post(True)
            now += .061
            self.assertIsNone(evaluator.frame())
            self.assertEqual(actuator.drive_command_for_actuation()['reason'], 'mission_command_expired')
            now += shared.drive_deadman_hold_s
            self.assertEqual(actuator.veto_reason(now), 'physical_start_permission')
            gpio.stop()
            self.assertEqual(gpio.motion_permission.deadline(), 0.)

    def test_reverse_recoveries_measure_from_a_zero_coordinate_and_heading(self):
        args = parse_args(['--official-run'])
        # The field origin falls halfway along each straight. Zero is an
        # ordinary captured coordinate and a common heading on the bottom lane.
        for source in ('planner_blocked_recovery', 'close_color_recovery', 'collision_recovery'):
            for axis, heading in (('x', 0.), ('y', 90.)):
                with self.subTest(source=source, axis=axis):
                    shared = SharedTelemetry(100, Pose(), 1.)
                    shared.race_timing['phase'] = 'navigation'
                    shared.drive_deadman_active_until = 104.
                    start = (0., -1.) if axis == 'x' else (1., 0.)
                    status = getattr(shared, source)
                    status.update(state='reversing', started_t=100., start_x=start[0],
                                  start_y=start[1], start_h=heading, path_h=heading, target_m=.12)
                    nav = dict(enabled=True, blocked=source == 'planner_blocked_recovery',
                               blocked_reason='blocked' if source == 'planner_blocked_recovery' else '',
                               hold=False, pose_confidence_ok=True, path=[{}, {}], section='bottom')
                    update = getattr(shared, 'update_' + source + '_command')
                    for displacement in (.05, .12):
                        pose = Pose(x=start[0] - (displacement if axis == 'x' else 0.),
                                    y=start[1] - (displacement if axis == 'y' else 0.), h=heading+3.)
                        command = update(pose, nav, args, 100. + displacement * 5.)
                        self.assertAlmostEqual(status['progress_m'], displacement)
                        self.assertAlmostEqual(status['heading_error_deg'], -3.)
                        if displacement == .05:
                            self.assertLess(command['target_speed_mps'], 0.)
                        else:
                            self.assertTrue(command['brake'])
                            self.assertEqual(command['reason'], source + '_done')

    def test_unpark_reverse_progress_uses_captured_zero_heading(self):
        shared = SharedTelemetry(100, Pose(), 1.)
        shared.unpark.update(state='reverse_setup', direction='COUNTER', reverse_start_x=0.,
                            reverse_start_y=-1., reverse_start_h=0., reverse_target_m=.15)
        shared.update_unpark_command(Pose(x=-.05, y=-1., h=60.), parse_args([]), 100.)
        self.assertAlmostEqual(shared.unpark['reverse_progress_m'], .05)

    def test_close_sign_retreat_checks_the_other_obstacles_and_its_actual_motion(self):
        from robot_core.perception import _close_sign_reverse_plan
        args = parse_args([])
        pose = Pose(x=1.0344, y=-.2147, h=93.33)
        sign = dict(id='right_60_50', x=.9, y=0., known=True)
        nav = dict(blocked_reason='color_conflict_close',
                   color_confirmation=dict(slot_id=sign['id'], recovery_target_m=.24))
        plan = lambda obstacles: _close_sign_reverse_plan(pose, args, obstacles, sign['id'], .24)
        self.assertAlmostEqual(plan([sign])['safe_distance_m'], .24)
        self.assertNotIn('retreating_from_sign', plan([sign, dict(id='behind', x=1.035, y=-.27)]))
        inside = _close_sign_reverse_plan(Pose(x=.98, y=-.19, h=84.), args, [sign], sign['id'], .24)
        self.assertEqual(inside['safe_distance_m'], 0.)
        offset = Pose(x=1.0001, y=-.2339, h=92.99)
        retreat = _close_sign_reverse_plan(offset, args, [sign], sign['id'], .24)
        self.assertAlmostEqual(retreat['safe_distance_m'], .24)
        self.assertAlmostEqual(retreat['retreating_from_sign']['minimum_distance_m'], math.hypot(.025,.025)+.010)
        for blocked_pose in (replace(offset, vx=.1), replace(offset, vh=20.), replace(offset, y=-.210)):
            self.assertEqual(_close_sign_reverse_plan(blocked_pose,args,[sign],sign['id'],.24)['safe_distance_m'], 0.)
        rear = dict(id='behind', x=offset.x, y=offset.y-.12)
        self.assertEqual(_close_sign_reverse_plan(offset,args,[sign,rear],sign['id'],.24)['safe_distance_m'], 0.)
        shared = SharedTelemetry(100, Pose(), 1.)
        shared.drive_deadman_active_until = 110.
        shared.runtime_perception = dict(obstacles=[sign])
        start = shared.update_close_color_recovery_command(pose, nav, args, 100.)
        self.assertLess(start['target_speed_mps'], 0.)
        self.assertEqual(start['steering_norm'], 0.)
        deviated = shared.update_close_color_recovery_command(replace(pose, h=pose.h+4.), nav, args, 100.05)
        self.assertTrue(deviated['brake'])
        self.assertEqual(deviated['reason'], 'front_sign_retreat_deviation')

    def test_stalled_sign_retreat_retries_only_the_remaining_displacement(self):
        args = parse_args([])
        shared = SharedTelemetry(100, Pose(), 1.)
        shared.drive_deadman_active_until = 110.
        shared.close_color_recovery.update(state='reversing', slot_id='test', started_t=100.,
                                           start_x=1., start_y=-.40, start_h=90., target_m=.20)
        nav = dict(blocked_reason='color_conflict_close', color_confirmation=dict(slot_id='test', recovery_target_m=.20))
        pose = Pose(x=1., y=-.45, h=90.)
        with patch('robot_core.perception.clear_color_confirmation_block') as clear:
            stopped = shared.update_close_color_recovery_command(pose, nav, args, 105.)
            self.assertTrue(stopped['brake'])
            self.assertEqual(stopped['reason'], 'close_color_recovery_timeout')
            retry = shared.update_close_color_recovery_command(pose, nav, args, 105.02)
            self.assertLess(retry['target_speed_mps'], 0.)
            self.assertAlmostEqual(shared.close_color_recovery['target_m'], .15)
            clear.assert_not_called()

    def test_late_web_snapshot_cannot_reenable_or_disable_live_obstacle_discovery(self):
        from robot_core.perception import obstacle_detection_allowed_for_scan
        args = parse_args([])
        owner = RobotPerception.__new__(RobotPerception)
        owner.args = args
        owner.shared = SharedTelemetry(100, Pose(), 1.)
        owner.shared.race_timing['phase'] = 'navigation'
        owner.defer_control_telemetry = True
        for locked in (True, False):
            nav = dict(full_gate_lock=locked)
            command = dict(t=100., target_speed_mps=.40)
            owner._refresh_control_runtime_payload(nav, command, 100.)
            # A slow debug writer finishes a view of the preceding decision.
            owner.shared.update_runtime_payload(dict(navigation=dict(full_gate_lock=not locked)))
            self.assertEqual(obstacle_detection_allowed_for_scan(owner.shared, {'status': 'locked'}, 'obstacle')[0],
                             not locked)
            self.assertEqual(owner.shared.cached_payload()['navigation'], nav)
            self.assertEqual(owner.shared.cached_payload()['drive_command'], command)

    def test_fast_connector_requires_map_supported_pose_at_the_motion_owner(self):
        args = parse_args(['--navigation-otos-travel-fallback', '--navigation-fast-steering'])
        owner = RobotPerception.__new__(RobotPerception)
        owner.args = args
        owner.competition_estimator = Mock()
        owner.competition_estimator.sample.side_effect = ValueError('map support stale')
        ref = SteeringReference(None, 0., .01, allow_relative_pose=False)
        result = owner.fast_navigation_steering(ref, 50., dict(target_speed_mps=.4))
        self.assertEqual(result['steering_tracking'], 'pose_unqualified')
        owner.competition_estimator.sample.assert_called_once_with(50., blocking=False, allow_otos_travel=False)

    def test_timing_metrics_do_not_need_the_mission_lock(self):
        shared = SharedTelemetry(100, Pose(), 1.0)
        finished = threading.Event()
        def collect():
            shared.record_timing("sample", 10., 10.01)
            shared.record_timing_and_metrics(metrics=[("sample", {"seq": 7})])
            finished.set()
        with shared.lock:
            task = threading.Thread(target=collect)
            task.start()
            separate = finished.wait(.5)
        task.join(1.)
        self.assertTrue(separate)
        sample = shared.timing_snapshot(keys=("sample",))["sample"]
        self.assertEqual(sample["seq"], 7)
        self.assertAlmostEqual(sample["duration_ms"], 10.)

    def test_parking_rest_checks_raw_motion_and_receipt(self):
        samples = [Pose(t=10+i*.007, vx=.0265) for i in range(19)]
        now = 10.13
        self.assertTrue(stationary_otos_window(samples, 9.98, now))
        self.assertFalse(stationary_otos_window(samples, None, now))
        self.assertFalse(stationary_otos_window(samples, 10.01, now))
        self.assertFalse(stationary_otos_window(samples, 9.98, 10.16))
        self.assertFalse(stationary_otos_window(samples[:7]+samples[12:], 9.98, now))
        self.assertFalse(stationary_otos_window([replace(p, x=.020*(p.t-10)) for p in samples], 9.98, now))
        self.assertFalse(stationary_otos_window(samples[:-1]+[replace(samples[-1], otos_status_raw=0x80)], 9.98, now))
        bay = Bay(.3275, .345, .20)
        maneuver = ParkingManeuver(bay, "COUNTER", .8)
        maneuver.tick(maneuver.lane, .0265, 0., now, True, True, [], displacement_rest=True)
        self.assertEqual(maneuver.state, "parking_entry")

    def test_staged_mission_mailbox_preserves_committed_packet_on_contention(self):
        import multiprocessing
        from robot_core.motion_process import LatestPacket
        box = LatestPacket(multiprocessing.get_context('spawn'), 4096, staged=True)
        original = {'issued':10., 'valid_until':10.060}
        self.assertTrue(box.put(original))
        with box.lock:
            self.assertFalse(box.put({'issued':30.}))
        self.assertEqual(box.take(0),(1,original))
        self.assertTrue(box.put({'issued':40.}))
        self.assertEqual(box.take(1),(2,{'issued':40.}))

    def test_repeat_heading_shortfall_reduces_brake_lead_once_per_attempt(self):
        bay = Bay(.3275, .345, .20)
        maneuver = ParkingManeuver(bay, "COUNTER", .8)
        settled = Position(maneuver.target.x+.018, maneuver.target.y, math.radians(8))
        self.assertGreater(min(bay.margins(settled)),0)
        maneuver.next_leg = "finish"
        maneuver.final_turn_sign = -1.0
        # Exercise repeated finish checks without a usable retrace, then a new attempt.
        for attempt in (1, 1, 2, 2, 3, 4):
            maneuver.final_attempt = attempt
            maneuver.rest_since = 0
            maneuver.tick(settled, 0, 0, 2, True, True, [])
            expected = 0 if attempt==1 else -2.5 if attempt==2 else -4
            self.assertAlmostEqual(math.degrees(maneuver.final_brake_adjustment), expected)
            self.assertNotEqual(maneuver.state, "parked")

    def test_motion_authority_reads_coherent_plan_under_perception_lock_contention(self):
        shared = SharedTelemetry(720, Pose(), 1.0)
        args = parse_args([])
        args.drive_control_command_timeout_s = .10
        now = 100.0
        timing = []
        shared.update_drive_deadman(dict(active=True, visible=True, focused=True), now)
        plan = dict(enabled=True, preview_only=True, reason="ok", source="navigation",
                    t=now, target_speed_mps=.70, steering_norm=.18)
        path = object()
        with shared.lock:
            with patch("robot_core.perception.time.monotonic", return_value=now+.01):
                shared._publish_drive_preview_locked(plan, path)
                command, reference = shared.motion_authority_for_actuation(args, timing)
            self.assertTrue(command["actuation_allowed"])
            self.assertEqual(timing, [now+.01])
            self.assertEqual(reference, (command["published_t"], path))
            self.assertEqual(command["t"], now)
            with patch("robot_core.perception.time.monotonic", return_value=now+.12):
                command, _ = shared.motion_authority_for_actuation(args, [])
            self.assertFalse(command["actuation_allowed"])
            self.assertTrue(command["brake"])
            self.assertEqual(command["reason"], "stale_command")

    def test_motion_authority_observes_new_near_field_and_deadman_without_new_plan(self):
        shared = SharedTelemetry(720, Pose(), 1.0)
        args = parse_args([])
        args.navigation_otos_travel_fallback = True
        args.collision_lidar_active_hard_brake = True
        now = 100.0
        post = dict(active=True, visible=True, focused=True)
        shared.update_drive_deadman(post, now)
        with patch("robot_core.perception.time.monotonic", return_value=now+.015):
            with shared.lock:
                shared._publish_drive_preview_locked(dict(enabled=True, preview_only=True, source="navigation",
                    reason="ok", t=now, target_speed_mps=.70))
                self.assertTrue(shared.motion_authority_for_actuation(args, [])[0]["actuation_allowed"])
                shared.collision_supervisor = dict(lidar=dict(trigger=True, scan_t=now+.010))
                stopped = shared.motion_authority_for_actuation(args, [])[0]
                self.assertEqual(stopped["reason"], "collision_lidar_hard_brake")
                self.assertEqual(stopped["collision_recovery"]["episode_started_t"], now+.015)
                self.assertEqual(shared.collision_recovery["state"], "idle")
            shared.update_collision_recovery_command(Pose(t=now+.015), {}, args, now+.015)
            self.assertEqual(shared.collision_recovery["episode_started_t"], now+.015)
            with shared.lock:
                shared.update_drive_deadman(dict(post, active=False), now+.015)
                command, _ = shared.motion_authority_for_actuation(args, [])
            self.assertEqual(command["reason"], "deadman")
            self.assertFalse(command["actuation_allowed"])

    def test_motion_owner_uses_measured_epoch_and_preserves_map_limits(self):
        from robot_core.motion_process import FieldPose, measurement_imports
        measurement_imports()
        estimator = FieldPose()
        for i in range(5):
            estimator.history.observe(Pose(t=1+i*.01, x=.005*i, vx=.5))
        estimator.snapshot = dict(row=[1.015, 1.5, 1.6, math.pi/2, 0., .5, 0., 1.015],
            last_source=1.01, last_map=.98, published_s=1.03, xy_sigma_m=.02,
            translation_quality=dict(translation_used=True), map_support=[],
            otos_map_travel_m=.04, map_unapplied_m=.004)
        p = estimator.sample(1.045, allow_otos_travel=True)
        self.assertAlmostEqual(p.x, 0.)
        self.assertAlmostEqual(p.y, .1125)
        self.assertAlmostEqual(p.h, 90.)
        self.assertAlmostEqual(p.vy, .5)
        self.assertAlmostEqual(p.t, 1.04)
        self.assertAlmostEqual(p.map_age_s, .065)
        self.assertAlmostEqual(p.otos_map_travel_m, .055)
        # A fresh map release can predict to a time later than the last raw sample.
        # Its field anchor and once-only blend still allow that real sample to drive steering.
        estimator.snapshot["row"][0] = 1.042
        estimator.snapshot.update(motion_anchor=(1.01, 1.5, 1.6, math.pi/2),
            motion_blend=(1.02, .055, (.001,0.), (.0065,0.)))
        p = estimator.sample(1.045, allow_otos_travel=True)
        self.assertAlmostEqual(p.x,.003)
        self.assertAlmostEqual(p.y,.115)
        self.assertAlmostEqual(p.source_t,1.04)
        # A map newer than the mission's OTOS queue has no mission travel estimate yet.
        estimator.snapshot.update(motion_anchor=(1.02,1.5,1.6,math.pi/2),
                                  otos_map_travel_m=None, last_map=1.02)
        p = estimator.sample(1.045, allow_otos_travel=True)
        self.assertAlmostEqual(p.source_t,1.04)
        self.assertAlmostEqual(p.otos_map_travel_m,.010)
        estimator.snapshot["otos_map_travel_m"] = .19
        self.assertEqual(estimator.sample(1.045, allow_otos_travel=True).otos_travel_mode, "")
        estimator.snapshot["last_map"] = .73
        with self.assertRaisesRegex(ValueError, "map support stale"):
            estimator.sample(1.045, allow_otos_travel=True)
        estimator.snapshot["last_map"] = 1.02
        with self.assertRaisesRegex(ValueError, "stale"):
            estimator.sample(1.25, allow_otos_travel=True)
        estimator.history.observe(Pose(t=1.05, otos_status_raw=64))
        with self.assertRaisesRegex(ValueError, "OTOS fault"):
            estimator.sample(1.055, allow_otos_travel=True)

    def test_motion_authority_expiry_stop_generation_and_parking_steer(self):
        import multiprocessing
        import time
        from robot_core.motion_process import LatestPacket, MotionView, measurement_imports, stopped
        measurement_imports()
        box = LatestPacket(multiprocessing.get_context("spawn"), 65536)
        owner = MotionView(SimpleNamespace(navigation_otos_travel_fallback=True), box)
        cmd = dict(source="smart_parking", reason="ok", actuation_allowed=True, allow_reverse=True,
                   target_speed_mps=-.15, steering_norm=.84, steering_deg=22.,
                   smart_parking={"state":"parking_final"})
        now = time.monotonic()
        meta = dict(issued=now, valid_until=now+1, reference=None, estimator=(None,None),
                    clearance=None, led=({},{}), stop_seq=0, last_stop=None)
        hold = stopped("optical_veto", cmd)
        self.assertTrue(hold["brake_preserve_steering"])
        owner.competition_estimator.sample = Mock(return_value=SimpleNamespace(otos_travel_mode="",
                                                                              otos_map_travel_m=0.))
        self.assertTrue(box.put(dict(meta, command=cmd)))
        self.assertEqual(owner.drive_command_for_actuation()["steering_norm"], .84)
        # Stop followed by resume before the motor process wakes up.
        self.assertTrue(box.put(dict(meta, command=hold, last_stop=hold, stop_seq=1)))
        self.assertTrue(box.put(dict(meta, command=cmd, last_stop=hold, stop_seq=1)))
        self.assertEqual(owner.drive_command_for_actuation()["reason"], "optical_veto")
        self.assertTrue(owner.drive_command_for_actuation()["actuation_allowed"])
        self.assertTrue(box.put(dict(meta, command=cmd, stop_seq=1, valid_until=now-.001)))
        expired = owner.drive_command_for_actuation()
        self.assertFalse(expired["actuation_allowed"])
        self.assertEqual(expired["steering_norm"], .84)

    def test_motion_checks_optical_pipe_and_original_plan_without_a_new_command(self):
        import multiprocessing
        import time
        from unittest.mock import patch
        from robot_core.motion_process import LatestPacket, MotionView, measurement_imports
        measurement_imports()
        ctx = multiprocessing.get_context("spawn")
        box, optical = LatestPacket(ctx, 65536), LatestPacket(ctx, 256)
        owner = MotionView(SimpleNamespace(navigation_otos_travel_fallback=True,
                                          external_optical_require_fresh=True), box, optical=optical, terminal=12)
        owner.competition_estimator.sample = Mock(return_value=SimpleNamespace(otos_travel_mode=""))
        now = time.monotonic()
        command = dict(source="smart_parking", reason="ok", actuation_allowed=True, target_speed_mps=.15)
        meta = dict(issued=now, valid_until=now+2, plan_deadline=now+1, reference=None,
                    estimator=(None,None), clearance=None, led=({},{}), stop_seq=0, last_stop=None)
        box.put(dict(meta, command=command))
        with patch("robot_core.motion_process.os.read", side_effect=BlockingIOError):
            self.assertEqual(owner.drive_command_for_actuation()["reason"], "external_optical_pose_stale")
            optical.put((now+5, False))
            self.assertTrue(owner.drive_command_for_actuation()["actuation_allowed"])
            optical.put((now+5, True))
            self.assertEqual(owner.drive_command_for_actuation()["reason"], "external_optical_clearance")
            optical.put((now+5, False))
            with patch("robot_core.motion_process.time.monotonic", return_value=now+1.01):
                self.assertEqual(owner.drive_command_for_actuation()["reason"], "mission_plan_expired")
        with patch("robot_core.motion_process.os.read", return_value=b""):
            self.assertEqual(owner.drive_command_for_actuation()["reason"], "foreground_supervisor_closed")

    def exercise(self, direction, lane_name, starting_error=0.0, interrupt=False, corner=False, obstacle=None,
                 policy="baseline", virtual_layout=None, bay_start=False, fast_steering=False, lap_speed=.70,
                 discovered_sign=None, late_discovery=False, witness=None, approach_offset=None):
        reset_competition_navigation()
        race = ["--resume-completed-laps", "3", "--resume-bottom-lane", lane_name]
        if virtual_layout is not None:
            cap = str(lap_speed) if bay_start else "0.50"
            race = ["--resume-completed-laps", "0", "--lab-virtual-obstacles",
                    "--drive-command-max-speed-mps", cap, "--navigation-obstacle-mode-max-speed-mps", cap]
            if bay_start:
                race.append("--lab-rolling-bay-exit")
            for sign in virtual_layout:
                race.extend(["--resume-obstacle", sign])
        if discovered_sign:
            from competition_international_simulation import scan_field
            import multiprocessing
            from robot_core.command_authority import AuthorityChannel, Evaluator
            from robot_core.motion_process import LatestPacket, MotionView, measurement_imports
            with patch.dict(sys.modules, simulated_adapter_modules()):
                from perception_web_test import PhysicalDeadmanThread
            with patch('sys.platform', 'linux'):
                args = parse_args(['--official-run', '--direct-competition-control',
                                   '--drive-command-max-speed-mps', str(lap_speed),
                                   '--navigation-obstacle-mode-max-speed-mps', str(lap_speed)])
        else:
            args = parse_args([
                "--race-mode", "obstacle", "--navigation-direction", direction.lower(), *race,
                "--no-camera-color", "--no-competition-start-gate", "--no-initial-localization",
                "--competition-localization", "v98" if fast_steering else "midpoint-xy",
                *(["--navigation-fast-steering"] if fast_steering else []),
                "--drivebase-motor-profile", "german-final", "--drivebase-speed-controller", policy,
                "--start-x", "0", "--start-y", "0", "--start-h", "0",
            ] + (["--resume-obstacle", obstacle] if obstacle else []))
        bay = Bay.from_args(args)
        lane_width = {"outer_pass": 0.4, "center": 0.5, "inner_pass": 0.6, "inner_tight": 0.8}[lane_name]
        stop, _, _ = bay.targets(direction, lane_width)
        entry_x = (1.10 if corner else 0.49) * (1 if direction == "CLOCK" else -1)
        if virtual_layout is not None:
            entry_x = -1.20  # The same fixed west-home area as the live wrapper.
        position = Position(entry_x, stop.y, stop.yaw)
        if bay_start:
            position = bay.targets(direction, lane_width)[2]
        empty = np.zeros((0, 2))
        clock = 100.0
        speed, yaw_rate = 0.0, 0.0
        recorded_states = set()
        recorded_laps = set()
        exit_speeds = []
        parking_policies = set()
        staging_speeds = []
        fast_ticks = 0
        interrupted = False
        injected = False
        pose_before_offset = None
        sign_samples = []
        observed_holds = set()
        recovery_events = []
        passing_offsets = []
        clearance_by_lap = {}
        sign_clearance = math.inf
        wall_clearance_at_sign = math.inf
        if discovered_sign:
            sign_id, sign_color = discovered_sign
            real_slot = next(s for s in obstacle_slots(args) if s["id"] == sign_id)
            face = np.column_stack((np.linspace(-.018, .018, 36), np.zeros(36)))
            sign_points = face + [real_slot["x"], real_slot["y"]]
        dt = 1 / args.drive_control_rate
        estimator_patch = patch("robot_core.perception.CompetitionEstimator") if fast_steering else nullcontext()
        with estimator_patch, patch("robot_core.perception.time.monotonic", side_effect=lambda: clock):
            # This simulation supplies its own observations, including on a Pi with a live camera.
            camera = CameraColorAnalyzer(SimpleNamespace(no_camera_color=True)) if discovered_sign else None
            owner = RobotPerception(args, color_analyzer=camera)
            try:
                if discovered_sign:
                    button = PhysicalDeadmanThread(args, owner)
                    measurement_imports()
                    channel = AuthorityChannel('process', None, field=True, direct=True, poll=True, physical_start=True)
                    button.motion_permission = channel.physical_permission
                    channel.attach_direct(owner)
                    evaluator = Evaluator(args, channel)
                    outbox = LatestPacket(multiprocessing.get_context('spawn'), 512*1024, staged=True)
                    actuator = MotionView(args, outbox)
                    actuator.direct_authority = channel
                    actuator.competition_estimator.sample = lambda now, **kw: owner.shared.otos
                    start_points = scan_field(position.x, position.y, position.yaw, args, True)
                else:
                    owner.shared.initial_localization.update(enabled=False, status="locked")
                if fast_steering:
                    owner.competition_estimator.start_thread = None
                    owner.competition_estimator.close.return_value = None
                    owner.competition_estimator.worker.quality_snapshot.return_value = {"translation_used": True}
                    owner.competition_estimator.sample.side_effect = lambda now, **_: owner.shared.otos
                for index in range(round((110 if virtual_layout is not None or discovered_sign else 17) / dt)):
                    maneuver = owner.shared.parking_maneuver
                    if approach_offset and pose_before_offset is None:
                        side = 1 if direction == 'COUNTER' else -1
                        # Both mirrored fixtures travel north here, just before the first late sighting.
                        if side*position.x > .8 and -.366 <= position.y <= -.354 and math.sin(position.yaw) > .75:
                            pose_before_offset = dict(x=position.x, y=position.y, h_deg=math.degrees(position.yaw))
                            outward_m, outward_deg = approach_offset
                            position = Position(position.x + side*outward_m, position.y,
                                                wrap(position.yaw - side*math.radians(outward_deg)))
                    if maneuver is not None and starting_error and not injected:
                        position = Position(stop.x + starting_error, stop.y, stop.yaw)
                        injected = True
                    stale = interrupt and maneuver and maneuver.leg == "final" and not interrupted
                    pose = Pose(t=clock - (0.4 if stale else 0.0), x=position.x, y=position.y,
                                h=math.degrees(position.yaw), vx=speed * math.cos(position.yaw),
                                vy=speed * math.sin(position.yaw), vh=yaw_rate)
                    owner.shared.otos = pose
                    if discovered_sign:
                        pose.otos_travel_mode = ''
                        actuator.update_otos(pose)
                        button._post(button.start_button.observe(index in (3, 4)))
                    else:
                        owner.shared.drive_deadman_active_until = clock + 0.1
                    if index % 5 == 0:
                        if discovered_sign and not owner.initial_localizer.done and owner._competition_state(clock)['processing_allowed']:
                            owner.initial_localizer.add_scan(start_points)
                        fit = LidarPoseEstimate(valid=True, confidence=1.0, x=pose.x, y=pose.y, h=pose.h)
                        sensed = list(args.resume_obstacles) if owner.shared.race_world_restored else []
                        if discovered_sign:
                            dx, dy = real_slot["x"]-pose.x, real_slot["y"]-pose.y
                            bearing = wrap(math.atan2(dy, dx)-position.yaw)
                            visible_range = .32 if late_discovery and not sign_samples else .75
                            detected = real_slot
                            if math.hypot(dx, dy) <= visible_range and abs(bearing) < math.radians(66):
                                slots, hits, _, _ = detect_obstacle_slots(sign_points, args, set(), pose)
                                current, known, votes = owner.shared.update_obstacle_tracks(hits, args)
                                detected = next(slot for slot in slots if slot["id"] == sign_id)
                                if sign_id in hits:
                                    sign_samples.append(dict(real_measurement=True, measurement_id=str(index),
                                        label=sign_color, request_t=clock-.035, result_t=clock-.005,
                                        age_ms=5., confidence=.96))
                            else:
                                current, known, votes = owner.shared.update_obstacle_tracks(set(), args)
                            if sign_id in known or sign_id in current:
                                sensed = [dict(detected, current=sign_id in current, known=sign_id in known,
                                               recent_votes=votes.get(sign_id, 0), color_measurements=sign_samples[-16:],
                                               known_color=owner.shared.known_obstacle_colors.get(sign_id, ''))]
                        if virtual_layout is not None:
                            # Contradict the declared colours and let these observations disappear
                            # on alternate scans. Only the explicit layout belongs to the planner.
                            sensed = [dict(sign, color="UNKNOWN", known_color="", current=True)
                                      for sign in args.resume_obstacles] if index % 10 == 0 else []
                        owner.shared.update_runtime_perception(pose, fit, sensed, empty, empty, empty, clock)
                    payload = owner.update_control_preview()
                    if witness is not None:
                        nav = payload.get('navigation', {})
                        gate = next((g for g in nav.get('gate_decisions', []) if g['section'] == real_slot['section']
                                     and g['gate_idx'] == 1), {})
                        decision = (gate.get('lane_name'), gate.get('locked'), gate.get('reason'),
                                    nav.get('hold_reason'), nav.get('blocked_reason'),
                                    owner.shared.known_obstacle_colors.get(sign_id))
                        if not witness or decision != witness[-1]['decision']:
                            witness.append(dict(t=round(clock-100., 3), x=round(pose.x, 4), y=round(pose.y, 4),
                                                h=round(pose.h, 2), decision=decision, gate=gate,
                                                neighbors=[g for g in nav.get('gate_decisions', [])
                                                           if g['section'] == real_slot['section'] and g['gate_idx'] != 1]))
                    if virtual_layout is not None or discovered_sign:
                        nav = payload.get("navigation", {})
                        if nav.get("hold"):
                            observed_holds.add(nav["hold_reason"])
                        laps = nav.get("smart_parking_trigger", {}).get("completed_laps")
                        if laps is not None:
                            recorded_laps.add(laps)
                    if discovered_sign:
                        grant = evaluator.frame()
                        if grant is not None:
                            self.assertTrue(outbox.put(grant))
                        command = actuator.drive_command_for_actuation()
                    else:
                        command = owner.drive_command_for_actuation()
                    if command.get("steering_tracking") == "fast":
                        self.assertIn(command["source"], ("navigation", "unpark"))
                        self.assertTrue(command["actuation_allowed"])
                        fast_ticks += 1
                    if late_discovery and command.get("source") == "close_color_recovery":
                        event = command["reason"], bool(command["brake"]), command["target_speed_mps"] < 0.
                        if not recovery_events or recovery_events[-1] != event:
                            recovery_events.append(event)
                    recorded_states.add(owner.shared.smart_parking["state"])
                    if command.get("parking_speed_policy"):
                        self.assertTrue(command["direct_drive_brake"])
                        parking_policies.add(command["parking_speed_policy"])
                    if maneuver and maneuver.leg in ("entry", "staging", "final") and command["actuation_allowed"]:
                        self.assertTrue(command["direct_drive_brake"])
                        self.assertLessEqual(command["direct_drive_power"], 0)
                        if maneuver.leg == "staging":
                            staging_speeds.append(abs(command["target_speed_mps"]))
                    if stale:
                        self.assertEqual(command["reason"], "parking_pose_unqualified")
                        self.assertTrue(command["brake"])
                        interrupted = True
                    if owner.shared.smart_parking["state"] == "parked":
                        self.assertTrue(command["terminal_idle"])
                        self.assertEqual(command["steering_norm"], 0.0)
                        self.assertGreaterEqual(min(bay.margins(position)), 0.0)
                        break
                    target = command["target_speed_mps"] if command["actuation_allowed"] else 0.0
                    rolling = owner.shared.unpark["state"] == "rolling_bay_exit"
                    if rolling and (target or exit_speeds):
                        exit_speeds.append(target)
                    speed += max(-3.0*dt, min(3.0*dt, target - speed))
                    steer = command["steering_norm"]
                    if rolling:
                        radius = RADII[1 if steer > 0 else -1]
                        curvature = -math.tan(steer / 0.80 * math.atan(0.104 / radius)) / 0.104
                    elif abs(steer) == 0.80:
                        curvature = -math.copysign(1 / RADII[1 if steer > 0 else -1], steer)
                    else:
                        curvature = -math.tan(math.radians(40) * steer) / 0.104
                    yaw_rate = math.degrees(speed * curvature)
                    yaw_delta = speed * curvature * dt
                    yaw_mid = position.yaw + yaw_delta/2
                    position = Position(position.x + speed*dt*math.cos(yaw_mid),
                                        position.y + speed*dt*math.sin(yaw_mid),
                                        wrap(position.yaw + yaw_delta))
                    if discovered_sign and abs(position.x-real_slot["x"]) < .5:
                        sx, sy = real_slot["x"], real_slot["y"]
                        if abs(position.y-sy) < .35:
                            outline = bay.outline(position)
                            gap = _planner_recovery_polygon_rect_distance(
                                outline, sx-.025, sx+.025, sy-.025, sy+.025)
                            sign_clearance = min(sign_clearance, gap)
                            inner_gap = _planner_recovery_polygon_rect_distance(outline, -.5, .5, -.5, .5)
                            outer_gap = min(1.5-max(abs(x), abs(y)) for x, y in outline)
                            wall_clearance_at_sign = min(wall_clearance_at_sign, inner_gap, outer_gap)
                            lap = len(passing_offsets) + int(pose.y <= sy)
                            if gap < clearance_by_lap.get(lap, {}).get('distance_m', math.inf):
                                clearance_by_lap[lap] = dict(distance_m=gap, t=round(clock-100., 3), x=position.x,
                                    y=position.y, yaw_deg=math.degrees(position.yaw), speed_mps=speed,
                                    steering=steer, lookahead_m=payload['navigation'].get('lookahead_distance_m'),
                                    waypoint=payload['navigation'].get('active_waypoint_id'))
                        # The chosen right/COUNTER and left/CLOCK fixtures both travel north here.
                        if pose.y <= sy < position.y:
                            u = (sy-pose.y)/(position.y-pose.y)
                            passing_offsets.append(pose.x + u*(position.x-pose.x) - sx)
                    clock += dt
                else:
                    self.fail((position, recorded_states, owner.shared.unpark, command.get("reason")))
                self.assertTrue({"idle", "lap_stop", "parking_entry", "parking_final", "parked"} <= recorded_states)
                if args.drivebase_motor_profile == "german-final":
                    self.assertIn(policy, parking_policies)
                else:
                    # The current profile delegates forward speed control to DriveBase.
                    # Its reverse parking legs still use the direct-duty assertion above.
                    self.assertEqual(parking_policies, set())
                    self.assertEqual(args.drivebase_speed_controller, 'target-model' if discovered_sign else policy)
                self.assertLessEqual(min(staging_speeds), 0.13)
                if discovered_sign:
                    self.assertEqual(owner.shared.initial_localization['parking_decision'], 'PARK_'+direction)
                    if approach_offset:
                        self.assertIsNotNone(pose_before_offset, 'The off-line approach was never exercised')
                    self.assertTrue({0, 1, 2, 3} <= recorded_laps, recorded_laps)
                    self.assertEqual(owner.shared.known_obstacle_colors.get(sign_id), sign_color)
                    self.assertTrue(observed_holds, "The live sign never caused a decision hold")
                    if late_discovery:
                        self.assertTrue(recovery_events, "No close-discovery recovery was requested")
                    self.assertEqual(len(passing_offsets), 3, (passing_offsets, sign_clearance, recovery_events))
                    if witness is not None:
                        witness.append(dict(passing_offsets_m=passing_offsets, min_sign_clearance_m=sign_clearance,
                                            min_wall_clearance_near_sign_m=wall_clearance_at_sign,
                                            closest_by_pass=clearance_by_lap, recovery=recovery_events, parked=True,
                                            pose_before_offset=pose_before_offset))
                    self.assertTrue(all((d > 0 if sign_color == 'RED' else d < 0) for d in passing_offsets),
                                    (passing_offsets, sign_clearance, recovery_events))
                    self.assertGreater(sign_clearance, 0., (passing_offsets, sign_clearance, recovery_events))
                    self.assertGreater(wall_clearance_at_sign, 0.)
                elif virtual_layout is None:
                    self.assertGreater(max(staging_speeds), 0.16)
                else:
                    self.assertTrue({0, 1, 2, 3} <= recorded_laps, recorded_laps)
                    self.assertEqual(owner.shared.known_obstacle_slots, set())
                if bay_start and discovered_sign:
                    self.assertEqual(owner.shared.unpark["state"], "done")
                elif bay_start:
                    self.assertAlmostEqual(owner.shared.unpark["exit_lane_m"], 0.80)
                    self.assertEqual(owner.shared.unpark["reason"], "rolling_lane_handoff")
                    self.assertGreater(len(exit_speeds), 50)
                    self.assertEqual(min(exit_speeds), 0.16)
                    self.assertEqual(max(exit_speeds), 0.40)
                if fast_steering:
                    self.assertGreater(fast_ticks, 100)
                if direction == "CLOCK" and lane_name == "inner_tight" and not starting_error:
                    self.assertIn("parking_entry_release", recorded_states)
                if starting_error:
                    self.assertIn("parking_lane_adjust", recorded_states)
                if interrupt:
                    self.assertTrue(interrupted)
                if obstacle:
                    self.assertIn(obstacle.split("=")[0], owner.shared.known_obstacle_slots)
            finally:
                owner.close()

    def test_both_directions_and_all_lanes(self):
        for direction in ("CLOCK", "COUNTER"):
            for lane in ("outer_pass", "center", "inner_pass", "inner_tight"):
                with self.subTest(direction=direction, lane=lane):
                    self.exercise(direction, lane)

    def test_lane_miss_and_stale_sample_resume(self):
        self.exercise("COUNTER", "inner_pass", starting_error=0.045, interrupt=True)
        self.exercise("CLOCK", "inner_pass", starting_error=0.045)

    def test_corner_exit(self):
        for direction in ("CLOCK", "COUNTER"):
            with self.subTest(direction=direction):
                self.exercise(direction, "center", corner=True)

    def test_declared_obstacle_in_native_memory(self):
        self.exercise("CLOCK", "center", corner=True, obstacle="top_40_50=RED")

    def test_virtual_obstacles_complete_three_laps_before_parking(self):
        self.exercise("COUNTER", "center", virtual_layout=(
            "right_60_50=RED", "top_40_50=GREEN", "left_60_50=RED"))

    def test_three_laps_with_a_sign_discovered_while_driving_then_park(self):
        for direction, slot, color in (("COUNTER", "right_60_50", "RED"), ("CLOCK", "left_60_50", "GREEN")):
            with self.subTest(direction=direction):
                self.exercise(direction, "center", bay_start=True, fast_steering=True, discovered_sign=(slot, color))

    def test_late_lane_change_recovers_and_continues_to_parked(self):
        self.exercise("COUNTER", "center", bay_start=True, fast_steering=True,
                      discovered_sign=("right_60_50", "GREEN"), late_discovery=True)

    def test_late_sign_from_an_offset_approach_in_both_directions(self):
        for direction, slot, color in (("COUNTER", "right_60_50", "GREEN"), ("CLOCK", "left_60_50", "RED")):
            with self.subTest(direction=direction):
                self.exercise(direction, "center", bay_start=True, fast_steering=True, discovered_sign=(slot, color),
                              late_discovery=True, approach_offset=(-.030, -6.))

    def test_rolling_bay_to_green_gate_then_three_laps_and_park(self):
        self.exercise("COUNTER", "center", policy="target-model", bay_start=True, virtual_layout=(
            "bottom_60_100=GREEN", "right_60_50=RED", "top_40_50=GREEN", "left_60_50=RED"))

    def test_fast_steering_bay_to_green_gate_then_three_laps_and_park(self):
        self.exercise("COUNTER", "center", policy="target-model", bay_start=True, fast_steering=True, virtual_layout=(
            "bottom_60_100=GREEN", "right_60_50=RED", "top_40_50=GREEN", "left_60_50=RED"))

    def test_bay_departure_from_offset_starts_with_actuation_delay(self):
        bay = Bay.from_args(parse_args([]))
        obstacle = [(0.5, -.9, .05)]
        for x, y, h in ((1.712,.123,-4.3),(1.724,.112,2.6),(1.739,.106,7.5)):
            for lag in (.070,.110):
                with self.subTest(pose=(x,y,h), lag=lag):
                    pose = Position(x-1.5,y-1.5,math.radians(h))
                    departure = BayDeparture(bay,pose,.8,obstacle)
                    yaw_rate = 0.0
                    dt = .01
                    previous = [0.0]*round(lag/dt)
                    for tick in range(850):
                        request = departure.command(pose,math.degrees(yaw_rate))
                        if request is None:
                            break
                        previous.append(request)
                        applied = previous.pop(0)
                        radius = RADII[1 if applied > 0 else -1]
                        curvature = -math.tan(applied/.8*math.atan(.104/radius))/.104
                        speed = min(departure.speed_mps,tick*dt*.5)
                        yaw_rate = curvature*speed
                        middle = pose.yaw+.5*yaw_rate*dt
                        pose = Position(pose.x+speed*dt*math.cos(middle), pose.y+speed*dt*math.sin(middle),
                                        wrap(pose.yaw+yaw_rate*dt))
                    else:
                        self.fail((pose,departure.phase))
                    self.assertGreater(bay.clearance(pose,obstacle),.015)
                    self.assertLess(abs(pose.y+.7),.030)
                    self.assertLess(abs(math.degrees(pose.yaw)),10)

    def test_080_from_bay_three_laps_and_park(self):
        self.exercise("COUNTER", "center", policy="target-model", bay_start=True, fast_steering=True,
                      lap_speed=.80, virtual_layout=("bottom_60_100=GREEN", "right_60_50=RED",
                                                    "top_40_50=GREEN", "left_60_50=RED"))

    def test_supervisor_disconnect_blocks_actuation_even_with_browser_latch(self):
        reader, writer = os.pipe()
        with os.fdopen(reader, "rb"), os.fdopen(writer, "wb") as supervisor:
            os.set_blocking(reader, False)
            shared = SharedTelemetry(100, Pose(), 1.0)
            shared.terminal_control_fd = reader
            shared.drive_deadman_active_until = 105.0
            self.assertTrue(shared._simple_drive_deadman(100.0)["active"])
            supervisor.close()
            self.assertFalse(shared._simple_drive_deadman(100.0)["active"])

    def test_fast_steering_preserves_sampled_pursuit_on_the_planning_pose(self):
        args = parse_args([])
        path = [dict(x=.05*i, y=.004*i*i, distance_m=.05*i) for i in range(18)]
        plan = SteeringPath.from_navigation(dict(path=path, lookahead_distance_m=.32, straightness_metrics={}))
        pose = Pose(x=0, y=0, h=5)
        self.assertAlmostEqual(plan.curvature(pose, .18, .8), _curvature_to_point(pose, _lookahead_point(path,args,.32)))
        advanced = Pose(x=path[2]["x"], y=path[2]["y"], h=5)
        self.assertAlmostEqual(plan.curvature(advanced,.18,.8),
                               _curvature_to_point(advanced, _lookahead_point(path,args,.42)))
        self.assertIsNone(plan.curvature(Pose(x=0, y=-.5),.18,.8))

    def test_local_corner_study_preserves_projection_and_relative_pose_guards(self):
        path = [dict(x=-.9 + .035*i, y=.75+.0015*i*i, distance_m=.04*i) for i in range(22)]
        navigation = dict(path=path, lookahead_distance_m=.44, straightness_metrics=dict(mode="obstacle_speed",
            obstacle_speed_lookahead_min_m=.16, obstacle_speed_lookahead_max_m=.44,
            obstacle_speed_lookahead_max_speed_mps=1.))
        stock, short, feedforward = [SteeringPath.from_navigation(navigation, corner_study=mode)
                                     for mode in ("stock", "short", "feedforward")]
        pose = SimpleNamespace(x=-.9, y=.75, h=0., vx=1.32, vy=0., otos_travel_mode="")
        baseline = stock.curvature(pose, .18, .8)
        self.assertNotAlmostEqual(baseline, short.curvature(pose, .18, .8))
        self.assertNotAlmostEqual(baseline, feedforward.curvature(pose, .18, .8))
        self.assertLessEqual(abs(baseline-feedforward.curvature(pose,.18,.8)), 1.30 + 1.e-10)
        pose.otos_travel_mode = "relative"
        self.assertEqual(baseline, short.curvature(pose, .18, .8))
        self.assertEqual(baseline, feedforward.curvature(pose, .18, .8))
        pose.y = .10
        self.assertIsNone(feedforward.curvature(pose, .18, .8))
        self.assertEqual(short.corner_study_weight(pose, 1.32), 0.)

    def test_offset_course_corner_speed_cap_tapers_on_both_straights(self):
        for x, y, speed in ((.51, 1., 1.35), (.35, 1., 1.30), (.19, 1., 1.25),
                            (-.95, .68, 1.25), (-.95, .535, 1.30), (-.95, .39, 1.35)):
            self.assertAlmostEqual(offset_course_corner_speed_cap(SimpleNamespace(x=x, y=y)), speed)

    def test_fast_steering_respects_motion_owner_and_recovers_when_pose_returns(self):
        args = parse_args(["--competition-localization", "v98", "--navigation-fast-steering"])
        owner = RobotPerception.__new__(RobotPerception)
        owner.args = args
        owner.shared = SharedTelemetry(100, Pose(), 1.0)
        owner.competition_estimator = Mock()
        path = [dict(x=.05*i, y=.004*i*i, distance_m=.05*i) for i in range(18)]
        reference = SteeringReference(SteeringPath.from_navigation(dict(path=path, lookahead_distance_m=.32,
                                      straightness_metrics={})), 0.0, .05)
        owner.shared.drive_deadman_active_until = 101.0
        command = dict(enabled=True, preview_only=True, source="navigation", reason="ok", t=100.0,
                       target_speed_mps=.70, steering_norm=0.0, steering_deg=0.0)
        with patch("robot_core.perception.time.monotonic", return_value=100.02):
            owner.shared._publish_drive_preview_locked(command, reference)
            owner.competition_estimator.sample.side_effect = [Pose(t=100.015), ValueError("stale"), Pose(t=100.02), None]
            first = owner.drive_command_for_actuation()
            self.assertEqual(first["steering_tracking"], "fast")
            self.assertAlmostEqual(first["target_speed_mps"], .70)
            self.assertLess(first["steering_norm"], 0)
            blocked = owner.drive_command_for_actuation()
            self.assertEqual(blocked["reason"], "fast_steering_pose_unqualified")
            self.assertFalse(blocked["actuation_allowed"])
            self.assertTrue(blocked["brake"])
            self.assertEqual(owner.drive_command_for_actuation()["steering_tracking"], "fast")
            busy = owner.drive_command_for_actuation()
            self.assertTrue(busy["actuation_allowed"])
            self.assertEqual(busy["steering_tracking"], "pose_busy")
            owner.shared.drive_deadman_active_until = 0.0
            self.assertFalse(owner.drive_command_for_actuation()["actuation_allowed"])
            self.assertEqual(owner.competition_estimator.sample.call_count, 4)

    def test_target_model_on_lane_with_same_parking_sequence(self):
        self.exercise("CLOCK", "center", corner=True, policy="target-model")

    def test_bounded_travel_keeps_collision_and_route_gates(self):
        args = parse_args(["--competition-localization", "v98", "--navigation-fast-steering",
                           "--navigation-otos-travel-fallback"])
        owner = RobotPerception.__new__(RobotPerception)
        owner.args = args
        owner.shared = SharedTelemetry(100, Pose(), 1.0)
        owner.competition_estimator = Mock()
        route = [dict(x=.05*i, y=0., distance_m=.05*i) for i in range(18)]
        path = SteeringPath.from_navigation(dict(path=route, lookahead_distance_m=.32, straightness_metrics={}))
        owner.shared.drive_deadman_active_until = 101.0
        clear_scan = dict(usable=True, scan_t=100., source="scan_receipt", status="miss",
                          received_t=100.005, published_t=100.006)
        owner.shared.collision_supervisor["lidar"] = dict(usable=False, scan_t=99.5)
        owner.shared._publish_drive_preview_locked(dict(enabled=True, preview_only=True, source="navigation",
            reason="ok", t=100.0, target_speed_mps=.70, steering_norm=0., steering_deg=0.),
            SteeringReference(path, 0., .05))
        for mode, y, scan, speed, reason in (
                ('relative',0.,clear_scan,.70,'clear'), ('slow',0.,clear_scan,.70,'clear'),
                ('slow',.12,clear_scan,0.,'clear'),
                ('slow',0.,dict(clear_scan, warning_hit=True),.70,'warning_returns'),
                ('slow',0.,dict(clear_scan, hit=True),0.,'hard_returns'),
                ('slow',0.,dict(clear_scan, scan_t=99.5, hit=True),.70,'stale_scan'),
                ('slow',0.,dict(clear_scan, usable=False, status="yaw_rate"),.70,'yaw_rate'),
                ('slow',0.,None,.70,'missing_scan'), ('',0.,clear_scan,.70,None)):
            with self.subTest(mode=mode, y=y, scan=scan), patch("robot_core.perception.time.monotonic", return_value=100.02):
                owner._otos_travel_near_field = scan
                owner.competition_estimator.sample.return_value = SimpleNamespace(
                    x=0., y=y, h=0., t=100.01, otos_travel_mode=mode)
                cmd = owner.drive_command_for_actuation()
                self.assertAlmostEqual(cmd["target_speed_mps"], speed)
                self.assertEqual(bool(cmd.get("brake")), speed == 0.)
                self.assertEqual(cmd["localization_coast"], mode == 'slow' and speed > 0.)
                self.assertEqual(cmd.get("steering_tracking_near_field_reason"), reason)
                if scan and scan["scan_t"] == 100. and mode:
                    self.assertAlmostEqual(cmd["steering_tracking_near_field_age_ms"], 20)

    def test_recent_turn_suppresses_older_near_field_hit_but_a_fresh_confirmed_hit_brakes(self):
        args = parse_args(["--competition-localization", "v98", "--navigation-fast-steering",
                           "--navigation-otos-travel-fallback"])
        owner = RobotPerception.__new__(RobotPerception)
        owner.args = args
        owner.shared = SharedTelemetry(100, Pose(), 1.0)
        owner.competition_estimator = Mock()
        route = [dict(x=.05*i, y=.001*i*i, distance_m=.05*i) for i in range(18)]
        path = SteeringPath.from_navigation(dict(path=route, lookahead_distance_m=.32, straightness_metrics={}))
        owner.shared.drive_deadman_active_until = 101.0
        with patch("robot_core.perception.time.monotonic", return_value=100.20):
            owner.shared._publish_drive_preview_locked(dict(enabled=True, preview_only=True, source="navigation",
                reason="ok", t=100.20, target_speed_mps=.70, steering_norm=0., steering_deg=0.,
                direct_drive_power=.25, direct_drive_brake=True), SteeringReference(path, 0., .05))
        owner.competition_estimator.sample.return_value = SimpleNamespace(
            x=0., y=0., h=0., vx=.64, vy=0., t=100.22, otos_travel_mode="relative")
        owner._otos_travel_near_field = dict(usable=True, hit=True, scan_t=100.20)
        owner.shared.otos = Pose(t=100.22, vh=90)
        with patch("robot_core.perception.time.monotonic", return_value=100.23):
            turning = owner.drive_command_for_actuation()
            self.assertTrue(turning["actuation_allowed"])
            self.assertEqual(turning["target_speed_mps"], .70)
            self.assertEqual(turning["steering_tracking_near_field_reason"], "yaw_rate")
        owner.shared.otos = Pose(t=100.24, vh=0)
        owner._otos_travel_near_field = dict(usable=True, hit=True, scan_t=100.245)
        with patch("robot_core.perception.time.monotonic", return_value=100.25):
            clear_pose = owner.drive_command_for_actuation()
            self.assertTrue(clear_pose["brake"])
            self.assertEqual(clear_pose["steering_tracking_near_field_reason"], "hard_returns")

    def test_estimator_hold_brakes_without_centering_either_parking_arc(self):
        args = parse_args([])
        for leg, steer in (("entry", .80), ("final", -.80)):
            with self.subTest(leg=leg), patch("robot_core.perception.time.monotonic", return_value=100.0):
                shared = SharedTelemetry(99, Pose(), 1.0)
                maneuver = ParkingManeuver(Bay.from_args(args), "COUNTER", .50)
                maneuver.leg, maneuver.state = leg, "parking_" + leg
                maneuver.motion = Motion(maneuver.lane, .15, -1, steer)
                maneuver.armed_at = 99.9
                shared.parking_maneuver = maneuver
                shared.drive_deadman_active_until = 101.0
                shared._publish_drive_preview_locked(dict(enabled=True, preview_only=True, t=99.98,
                    source="smart_parking", reason="ok", steering_norm=steer, direct_drive_power=-.17))
                for stamp in (100.00, 100.04):
                    shared.update_competition_wait_command("competition_estimator: test", stamp, pause_parking=True)
                    command = shared.drive_command_for_actuation(args, stamp)
                    self.assertFalse(command["actuation_allowed"])
                    self.assertEqual(command["steering_norm"], steer)
                    self.assertTrue(command["brake_preserve_steering"])
                    self.assertIsNone(command["direct_drive_power"])
                self.assertEqual(maneuver.armed_at, 99.9)
                shared.drive_deadman_active_until = 0.
                command = shared.drive_command_for_actuation(args, 100.05)
                self.assertEqual(command["steering_norm"], 0.0)
                self.assertFalse(command["brake_preserve_steering"])

    def test_recorder_close_retries_same_session_after_lost_reply(self):
        with patch.object(sys, "path", [str(Path(__file__).resolve().parents[2] / "tools" / "measurement"), *sys.path]):
            from calibration_tracking import TrackingClient
        client = TrackingClient.__new__(TrackingClient)
        client.stop_event = threading.Event()
        client.thread = None
        client.session_id = "previous-cycle"
        client.event = Mock()
        receipt = dict(active=False, recording_finalized=True)
        client.request = Mock(side_effect=[TimeoutError("reply lost"), receipt])
        with patch("calibration_tracking.time.sleep"):
            self.assertEqual(client.close(retry_for_s=1.0), receipt)
        self.assertEqual(client.request.call_count, 2)
        self.assertTrue(all(call.args == ("/sessions/stop", dict(session_id="previous-cycle"))
                            for call in client.request.call_args_list))
        client.event.assert_called_once_with("tracking_finalization_retry", error="reply lost")
        self.assertIsNone(client.session_id)

    def test_lidar_receipt_near_field_uses_returns_and_rejects_missing_coverage(self):
        args = parse_args([])
        a = np.linspace(-math.pi, math.pi, 1081)
        pose = Pose(t=100.0,vx=.65)
        scan = LidarScanInput(ranges=tuple(np.ones_like(a)), angle_min=a[0],
                              angle_increment=a[1]-a[0], range_min=.05, range_max=8.)
        self.assertEqual(lidar_receipt_near_field(scan, pose, pose, args, 100.0, 100.02)["status"], "miss")
        clip = lidar_receipt_near_field(scan, pose, Pose(t=100.021), args, 100.021, 100.020)
        self.assertEqual(clip["status"], "miss")
        self.assertEqual(clip["scan_t"], 100.020)
        self.assertEqual(lidar_receipt_near_field(scan, pose, pose, args, 100.025, 100.020)["status"], "invalid_scan")
        hit = np.where(abs(a+math.radians(args.lidar_offset_h)) < .15, .23, 1.)
        result = lidar_receipt_near_field(replace(scan,ranges=tuple(hit)), pose, pose, args, 100.0, 100.02)
        self.assertTrue(result["hit"])
        pose.vh = 80
        self.assertEqual(lidar_receipt_near_field(scan, pose, pose, args, 100.0, 100.02)["status"], "yaw_rate")
        pose.vh = 0
        incomplete = replace(scan,ranges=tuple(np.where(abs(a+math.radians(args.lidar_offset_h)) < .7, np.inf, 1.)))
        gap = lidar_receipt_near_field(incomplete, pose, pose, args, 100.0, 100.02)
        self.assertFalse(gap["usable"])
        self.assertEqual(gap["status"], "insufficient_forward_returns")

    def test_lidar_clearance_is_published_before_the_processing_worker(self):
        owner = RobotPerception.__new__(RobotPerception)
        owner.args = parse_args(["--competition-localization", "v98", "--navigation-fast-steering",
                                 "--navigation-otos-travel-fallback"])
        owner.shared = SharedTelemetry(100, Pose(), 1.)
        owner.shared.otos = Pose(t=100.0,vx=.65)
        owner._otos_travel_near_field = None
        owner._competition_state = Mock(return_value={"processing_allowed":True})
        owner._record_lidar_rate_event = Mock(return_value={})
        owner._scan_times = Mock(return_value=(99.98,100.02,.000037,"header"))
        owner.competition_estimator = Mock()
        owner.lidar_processing_worker = SimpleNamespace(enabled=True)
        a = np.linspace(-math.pi, math.pi, 1081)
        scan = LidarScanInput(ranges=tuple(np.ones_like(a)), angle_min=a[0], angle_increment=a[1]-a[0],
                              range_min=.05, range_max=8.,receive_t=100.02)

        def delayed_worker(*_):
            # A stale processed snapshot neither supplies nor overwrites receipt-side clearance.
            owner.shared.collision_supervisor["lidar"] = {"scan_t":99.50,"trigger":False}
            gate = owner._otos_travel_clearance(100.025)
            self.assertEqual(gate["steering_tracking_near_field_reason"], "clear")
            self.assertEqual(gate["steering_tracking_near_field_source"], "scan_receipt")
            self.assertAlmostEqual(gate["steering_tracking_near_field_age_ms"], 25.)
            owner.shared.collision_supervisor["lidar"]["trigger"] = True
            gate = owner._otos_travel_clearance(100.025)
            self.assertEqual(gate["steering_tracking_near_field_reason"], "clear")

        owner.competition_estimator.add_scan.side_effect = lambda *_: self.assertIsNotNone(owner._otos_travel_near_field)
        owner._process_lidar_scan_with_processing_worker = delayed_worker
        with patch("robot_core.perception.time.monotonic",return_value=100.025):
            owner.process_lidar_scan(scan)

    def test_lidar_ingress_uses_current_sweeps_while_bulk_work_is_blocked(self):
        class Node:
            def __init__(self, *args, **kwargs):
                pass

            def create_subscription(self, message, topic, callback, qos):
                self.qos = qos

            def get_clock(self):
                return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=0))

        with patch.dict(sys.modules, simulated_adapter_modules(Node)):
            from perception_web_test import ScanNode
        perception = Mock()
        entered, release, finished = threading.Event(), threading.Event(), threading.Event()
        processed = []

        def bulk(scan, *, ingress_done):
            self.assertTrue(ingress_done)
            processed.append(scan.ranges[0])
            if len(processed) == 1:
                entered.set()
                release.wait(2)
            if scan.ranges[0] == 8:
                finished.set()

        perception.process_lidar_scan.side_effect = bulk
        node = ScanNode(SimpleNamespace(navigation_otos_travel_fallback=True, competition_start_gate=False),
                        perception, "/scan", None)
        scan = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0)),
                               angle_min=-1., angle_increment=.05, range_min=.05, range_max=10.,
                               scan_time=.066, time_increment=.001)
        try:
            for index in range(1, 9):
                scan.ranges = (index,)
                node.scan_cb(scan)
                if index == 1:
                    self.assertTrue(entered.wait(1))
            self.assertEqual(node.qos["depth"], 1)
            self.assertEqual([call.args[0].ranges[0] for call in perception.process_lidar_ingress.call_args_list],
                             list(range(1, 9)))
            self.assertEqual(processed, [1])
            self.assertEqual(node.skipped_bulk_scans, 3)
            release.set()
            self.assertTrue(finished.wait(1))
            self.assertEqual(processed, [1, 5, 6, 7, 8])
        finally:
            release.set()
            node.stop_scan_worker()

    def test_rolling_duty_ceiling_can_reproduce_the_old_run(self):
        inputs = (.70,.60,.013,0.,0.,1.,True)
        self.assertAlmostEqual(target_model_duty(*inputs)[0], .33344)
        self.assertGreater(target_model_duty(*inputs, duty_ceiling=.40)[0], .37)
        self.assertLessEqual(target_model_duty(*inputs, duty_ceiling=.40)[0], .40)

    def test_current_motor_forward_controller_uses_configured_target_model_ceiling(self):
        from contextlib import nullcontext
        with patch.dict(sys.modules, simulated_adapter_modules()):
            from robot_core.drivebase import DriveBaseV2, DriveConfig
        for ceiling in (.33344, .40):
            drive = DriveBaseV2.__new__(DriveBaseV2)
            drive.cfg = DriveConfig(motor_profile="current-drive-brake", speed_controller="target-model",
                                    target_model_max_duty=ceiling)
            drive._timed_cmd_lock = Mock(return_value=nullcontext())
            drive._mode, drive._v_cmd_user = "VEL", .70
            drive._select_velocity_feedback = Mock(return_value=(.50, "otos", 0.))
            drive._route_controller, drive._route_direction, drive._route_output_mode = None, 0, None
            drive._runtime_max_command_duty, drive._submode = .90, ""
            drive._soft_speed_limit_reference_mps = None
            drive._localization_coast = False
            drive._publish_motion, drive.ctrl = Mock(), Mock()
            for index in range(50):
                drive._apply_current_motor_velocity(100. + .01 * index, .01)
            self.assertLessEqual(drive._last_u_sent, ceiling)
            self.assertGreater(drive._last_u_sent, ceiling - .002)

    def test_otos_late_burst_is_recorded_and_only_timely_pose_reaches_control(self):
        with patch.dict(sys.modules, simulated_adapter_modules()):
            from perception_web_test import OTOSThread
        robot = Mock()
        capture = Mock()
        owner = OTOSThread(SimpleNamespace(), robot, native_capture=capture)
        late = Pose(t=100.04, x=.01, vx=.6)
        next_pose = Pose(t=100.05, x=.03, vx=.6)
        self.assertFalse(owner._consume_sample(late, 100., None, 0x02, 99.99))
        robot.update_otos.assert_not_called()
        self.assertFalse(capture.submit.call_args.args[0]["admitted_to_control"])
        self.assertTrue(owner._consume_sample(next_pose, 100.049, None, 0, 100.047))
        robot.update_otos.assert_called_once_with(next_pose)
        self.assertEqual(next_pose.otos_status_raw, 0x02)
        self.assertEqual(capture.submit.call_args.args[0]["status"], 0)

    def test_otos_process_delivers_ordered_samples_and_preserves_a_dropped_warning(self):
        import json
        from robot_core.otos_acquisition import Reading, SampleWriter
        with patch.dict(sys.modules, simulated_adapter_modules()):
            from perception_web_test import OTOSThread
        outbound, receiver = Mock(), Mock()
        packets = []
        def send(packet):
            if json.loads(packet)[0] == 2:
                raise BlockingIOError()
            packets.append(packet)
        outbound.send.side_effect = send
        writer = SampleWriter(outbound)
        for i, status in enumerate((0, 0x02, 0)):
            t = 100.0 + .01*i
            writer.send(Reading(t-.001, t, (0., 0., 0.), (.70, 0., 0.), None), status, t, t-.002, False)
        receiver.__enter__ = Mock(return_value=receiver)
        receiver.__exit__ = Mock(return_value=False)
        receiver.recv.side_effect = packets + [b""]
        robot, process, capture = Mock(), Mock(returncode=0), Mock()
        owner = OTOSThread(SimpleNamespace(otos_acquisition_process=True), robot, native_capture=capture)
        with patch("robot_core.otos_acquisition.start_process", return_value=(process, receiver)):
            owner._receive()
        admitted = [call.args[0] for call in robot.update_otos.call_args_list]
        self.assertEqual([p.t for p in admitted], [100., 100.02])
        self.assertEqual(admitted[-1].otos_status_raw, 0x02)
        self.assertEqual(capture.submit.call_args.args[0]["status"], 0)
        reader = robot.competition_estimator.control_odometry
        self.assertEqual([call.args[0] for call in reader.record_transport.call_args_list], [1, 3])
        process.wait.assert_called_once()

    def test_terminal_speed_caps(self):
        self.assertAlmostEqual(approach_speed_cap(0.09, 0, 0.60, 0.10), 0.15)
        self.assertAlmostEqual(approach_speed_cap(0.20, 0, 0.60, 0.10), math.sqrt(0.15**2 + 0.12))
        self.assertAlmostEqual(staging_speed_cap(0.060, 0.06, 0.20, True), 0.12)

    def test_geometry_matches_the_driven_v95_case(self):
        bay = Bay.from_args(parse_args([]))
        lane, staging, parked = bay.targets("COUNTER", 0.50)
        # v95's successful 50 cm case, in lower-left field coordinates.
        for pose, expected in ((lane, (1.934519, 0.500)),
                               (staging, (1.824943, 0.225400)),
                               (parked, (1.725500, 0.115000))):
            self.assertAlmostEqual(pose.x + 1.5, expected[0], places=6)
            self.assertAlmostEqual(pose.y + 1.5, expected[1], places=6)

    def test_short_staging_overshoot_rejoins_without_a_full_pull_forward(self):
        maneuver = ParkingManeuver(Bay.from_args(parse_args([])), "COUNTER", 0.50)
        maneuver.next_leg = "final"
        p = Position(1.8254 - 1.5, 0.193 - 1.5, math.radians(90.8))
        maneuver.tick(p, 0.0, 0.0, 110.0, True, True, [])
        maneuver.tick(p, 0.0, 0.0, 110.08, True, True, [])
        self.assertEqual(maneuver.leg, "stage_adjust")
        self.assertEqual(maneuver.motion.gear, 1)
        self.assertLess(maneuver.motion.distance, 0.04)

    def test_rejects_deep_staging_before_arming_the_final_arc(self):
        maneuver = ParkingManeuver(Bay.from_args(parse_args([])), "COUNTER", 0.50)
        maneuver.next_leg = "final"
        pose = Position(maneuver.stage.x, maneuver.stage.y - 0.016, maneuver.stage.yaw)
        maneuver.tick(pose, 0.0, 0.0, 110.0, True, True, [])
        maneuver.tick(pose, 0.0, 0.0, 110.08, True, True, [])
        self.assertEqual(maneuver.leg, "stage_adjust")
        self.assertEqual(maneuver.motion.gear, 1)

    def test_short_trim_releases_drive_on_the_recorded_overspeed(self):
        control = ParkingDutyController(0.10, "straight_alignment", short_trim=True)
        self.assertAlmostEqual(control.update(0.0, 0.02, 0.0), 0.105)
        self.assertEqual(control.update(0.236, 0.02, 0.004), 0.0)
        self.assertGreater(control.update(0.10, 0.02, 0.005), 0.0)
        self.assertEqual(control.phase, "regulate")

    def test_rechecks_staging_after_the_servo_settles(self):
        maneuver = ParkingManeuver(Bay.from_args(parse_args([])), "COUNTER", 0.50)
        maneuver.next_leg = "final"
        stage = maneuver.stage
        maneuver.tick(stage, 0.0, 0.0, 110.0, True, True, [])
        maneuver.tick(stage, 0.0, 0.0, 110.08, True, True, [])
        self.assertEqual(maneuver.leg, "final")
        revised_pose = Position(stage.x, stage.y - .016, stage.yaw)
        self.assertEqual(maneuver.tick(revised_pose, 0.0, 0.0, 110.22, True, True, []),
                         (0.0, 0.0, "staging_pose_changed_before_launch"))
        self.assertIsNone(maneuver.motion)
        maneuver.tick(revised_pose, 0.0, 0.0, 110.24, True, True, [])
        maneuver.tick(revised_pose, 0.0, 0.0, 110.31, True, True, [])
        self.assertEqual(maneuver.leg, "stage_adjust")

    def test_v98_parking_continues_without_replanning_and_brakes_on_source_loss(self):
        args = parse_args([
            "--race-mode", "obstacle", "--navigation-direction", "counter",
            "--no-camera-color", "--no-initial-localization", "--no-competition-start-gate",
            "--competition-localization", "v98",
        ])
        clock = 100.0
        with patch("robot_core.perception.CompetitionEstimator"), patch(
                "robot_core.perception.time.monotonic", side_effect=lambda: clock):
            owner = RobotPerception(args)
            try:
                parking = ParkingManeuver(Bay.from_args(args), "COUNTER", .50)
                lane = parking.lane
                owner.shared.parking_maneuver = parking
                owner.shared.initial_localization.update(enabled=False, status="locked")
                owner.shared.drive_deadman_active_until = 101.0
                owner.shared.otos = Pose(t=clock, x=lane.x, y=lane.y, h=0.0)
                owner.competition_estimator.close.return_value = None
                owner.competition_estimator.sample.side_effect = lambda now: Pose(t=now, x=lane.x, y=lane.y, h=0.0)
                with patch("robot_core.perception.build_navigation_debug") as planner:
                    owner.update_control_preview()
                    clock += .08
                    owner.update_control_preview()
                    self.assertEqual(parking.leg, "entry")
                    owner.competition_estimator.sample.side_effect = ValueError("test source gap")
                    clock += .01
                    owner.update_control_preview()
                    guarded = owner.drive_command_for_actuation()
                    self.assertFalse(guarded["actuation_allowed"])
                    self.assertTrue(guarded["brake"])
                    owner.competition_estimator.sample.side_effect = lambda now: Pose(t=now, x=lane.x, y=lane.y, h=0.0)
                    clock += .14
                    owner.update_control_preview()
                    self.assertTrue(owner.drive_command_for_actuation()["actuation_allowed"])
                    planner.assert_not_called()
            finally:
                owner.close()

    def test_v98_continues_committed_parking_arc_within_qualified_otos_budget(self):
        args = parse_args(["--race-mode", "obstacle", "--navigation-direction", "counter",
                           "--no-camera-color", "--no-initial-localization", "--no-competition-start-gate",
                           "--competition-localization", "v98", "--navigation-fast-steering",
                           "--navigation-otos-travel-fallback"])
        clock = 100.0
        with patch("robot_core.perception.CompetitionEstimator"), patch(
                "robot_core.perception.time.monotonic", side_effect=lambda: clock):
            owner = RobotPerception(args)
            try:
                parking = ParkingManeuver(Bay.from_args(args), "COUNTER", .50)
                owner.shared.parking_maneuver = parking
                owner.shared.initial_localization.update(enabled=False, status="locked")
                owner.shared.drive_deadman_active_until = 101.
                arc = Motion.turn(parking.stage, parking.target.yaw, -1)
                parking._start(arc, "final", 99.80, [])
                owner.shared._publish_drive_preview_locked(dict(enabled=True, preview_only=True, t=clock,
                    source="smart_parking", reason="ok", target_speed_mps=-.15, steering_norm=arc.steer))
                owner.competition_estimator.close.return_value = None
                owner.drive_feedback_pose = Mock(return_value=None)
                for travelled, expected_allowed in ((.05, True), (.11, False)):
                    pose = SimpleNamespace(t=clock, x=parking.stage.x, y=parking.stage.y,
                                           h=math.degrees(parking.stage.yaw), vx=0., vy=-.10, vh=42.,
                                           otos_travel_mode="relative", otos_map_travel_m=travelled)
                    owner.competition_estimator.sample.return_value = pose
                    owner.update_control_preview()
                    owner.competition_estimator.sample.assert_called_with(clock, allow_otos_travel=True)
                    command = owner.drive_command_for_actuation()
                    self.assertEqual(command["actuation_allowed"], expected_allowed)
                    self.assertEqual(command["steering_norm"], arc.steer)
                    if expected_allowed:
                        self.assertTrue(command["smart_parking"]["relative_arc"])
                    else:
                        self.assertTrue(command["brake"])
                        self.assertIn("travel budget exhausted", command["reason"])
                    clock += .02
            finally:
                owner.close()

    def test_v98_lane_stop_uses_the_pose_available_after_path_planning(self):
        args = parse_args([
            "--race-mode", "obstacle", "--navigation-direction", "counter",
            "--no-camera-color", "--no-initial-localization", "--no-competition-start-gate",
            "--competition-localization", "v98",
        ])
        with patch("robot_core.perception.CompetitionEstimator"), patch("robot_core.perception.time.monotonic", return_value=100.0):
            owner = RobotPerception(args)
            try:
                lane = Bay.from_args(args).targets("COUNTER", .50)[0]
                owner.shared.initial_localization.update(enabled=False, status="locked")
                owner.shared.drive_deadman_active_until = 101.0
                owner.shared.otos = Pose(t=100.0, x=lane.x, y=lane.y, h=0.0, vx=.16)
                estimator = owner.competition_estimator
                estimator.close.return_value = None
                estimator.worker.quality_snapshot.return_value = {"translation_used": True}
                estimator.sample.side_effect = [
                    Pose(t=99.97, x=lane.x-.031, y=lane.y, h=0.0, vx=.16),
                    Pose(t=100.0, x=lane.x-.010, y=lane.y, h=0.0, vx=.16),
                ]
                plan = dict(direction="COUNTER", section="bottom", pose_confidence_ok=True, hold=False,
                            smart_parking_trigger=dict(trigger=True, direction="COUNTER"),
                            smart_parking_alignment=dict(active=True, lane_m=.50))
                with patch("robot_core.perception.build_navigation_debug", return_value=plan) as planner:
                    owner.update_control_preview()
                    self.assertAlmostEqual(planner.call_args.args[0].x, lane.x-.031)
                command = owner.shared.get_drive_command_preview()
                self.assertEqual(command["reason"], "lap_stop")
                self.assertTrue(command["brake"])
                self.assertAlmostEqual(command["smart_parking"]["lane_brake_remaining_m"], .010)
            finally:
                owner.close()

    def test_brakes_for_a_lane_miss_before_using_the_entry_arc(self):
        maneuver = ParkingManeuver(Bay.from_args(parse_args([])), "COUNTER", 0.50)
        pose = Position(maneuver.lane.x + 0.015, maneuver.lane.y, maneuver.lane.yaw)
        maneuver.tick(pose, 0.0, 0.0, 110.0, True, True, [])
        maneuver.tick(pose, 0.0, 0.0, 110.08, True, True, [])
        self.assertEqual(maneuver.leg, "lane_adjust")
        self.assertEqual(maneuver.motion.gear, -1)

    def test_drive_brake_pwm_preserves_direction(self):
        from robot_core import hw_pwm
        with patch.object(hw_pwm, "set_fraction") as write:
            hw_pwm.set_drive_brake(-0.15)
            self.assertEqual(hw_pwm.get_drive_state()["mode"], "drive_brake")
            self.assertEqual(write.call_args_list[-2].args, (hw_pwm.PWM2_PATH, hw_pwm.DRIVE_PERIOD_NS, 1.0))
            self.assertEqual(write.call_args_list[-1].args, (hw_pwm.PWM3_PATH, hw_pwm.DRIVE_PERIOD_NS, 0.85))
            write.reset_mock()
            hw_pwm.set_drive_brake(0.12)
            self.assertEqual([item.args[2] for item in write.call_args_list], [1.0, 1.0, 1.0, 0.88])
            hw_pwm.set_drive_brake(0.0)
            self.assertEqual(hw_pwm.get_drive_state()["mode"], "brake")

    def test_brake_writer_yields_for_steering_only_when_braking_is_already_at_least_as_strong(self):
        with patch.dict(sys.modules, {"gpiod": ModuleType("gpiod")}):
            from robot_core import drivebase, hw_pwm
        for next_level, expected_order in ((.4, ["brake", "steer", "brake"]),
                                           (.8, ["brake", "brake", "steer"])):
            with self.subTest(next_level=next_level), patch.multiple(
                    hw_pwm, setup_pwm_servo=Mock(), setup_pwm_led=Mock(), setup_pwm_drive=Mock(), coast=Mock()
            ), patch.object(drivebase, "PWMLED", None):
                drive = drivebase.DriveBaseV2()
                entered = threading.Event()
                release = threading.Event()
                order = []

                def brake(*unused):
                    order.append("brake")
                    if len(order) == 1:
                        entered.set()
                        release.wait(1)

                with patch.object(drive, "_apply_motion_to_hardware", side_effect=brake), patch.object(
                        hw_pwm, "set_steering_angle", side_effect=lambda _: order.append("steer")):
                    drive._start_actuator_writer()
                    try:
                        drive._publish_motion("brake", brake_level=.4)
                        self.assertTrue(entered.wait(1))
                        steer_seq = drive._publish_steering(.1)
                        brake_seq = drive._publish_motion("brake", brake_level=next_level)
                        release.set()
                        drive._wait_for_steering_seq(steer_seq, timeout_s=1)
                        drive._wait_for_motion_seq(brake_seq, timeout_s=1)
                        self.assertEqual(order, expected_order)
                    finally:
                        release.set()
                        drive._stop_actuator_writer()

    def test_actuator_keeps_steering_and_brakes_while_telemetry_is_blocked(self):
        with patch.dict(sys.modules, simulated_adapter_modules()):
            from perception_web_test import DriveControlThread
            from robot_core import drivebase
        db = Mock()
        owner = Mock()
        collecting = threading.Event()
        release = threading.Event()
        brake_requested = threading.Event()
        steering_while_blocked = []
        ticks = 0

        def collect():
            collecting.set()
            if not release.wait(2):
                raise TimeoutError("test did not release telemetry")
            return {"measured_mps": 0.0}

        def command():
            nonlocal ticks
            ticks += 1
            if len(steering_while_blocked) == 8:
                return {"actuation_allowed": False, "reason": "collision", "brake": True}
            return {"actuation_allowed": True, "steering_norm": (ticks % 10) / 10, "target_speed_mps": .3}

        def steer(value, **kwargs):
            if value and collecting.is_set() and not release.is_set():
                steering_while_blocked.append(value)

        db.get_telemetry.side_effect = collect
        db.set_steering.side_effect = steer
        db.brake.side_effect = lambda *args, **kwargs: brake_requested.set()
        owner.drive_command_for_actuation.side_effect = command
        args = parse_args(["--enable-drive-control", "--no-led-status"])
        drive = DriveControlThread(args, owner)
        with patch.dict(sys.modules, {"robot_core.drivebase": drivebase}), \
                patch.object(drivebase, "DriveBase", return_value=db), patch.object(drive, "_open_drive_debug_log"):
            drive.start()
            try:
                self.assertTrue(collecting.wait(1))
                self.assertTrue(brake_requested.wait(1))
                self.assertEqual(len(steering_while_blocked), 8)
                owner.update_drivebase_telemetry.assert_not_called()
            finally:
                release.set()
                drive.stop()

    def test_steering_trace_counts_completed_writes_and_pwm_dedupes_separately(self):
        with patch.dict(sys.modules, {"gpiod": ModuleType("gpiod")}):
            from robot_core import drivebase, hw_pwm
        with patch.multiple(hw_pwm, setup_pwm_servo=Mock(), setup_pwm_led=Mock(),
                            setup_pwm_drive=Mock(), coast=Mock()), patch.object(drivebase, "PWMLED", None):
            drive = drivebase.DriveBaseV2()
            with patch.object(hw_pwm, "set_steering_angle", side_effect=[True, False, OSError("test"), True]):
                drive._start_actuator_writer()
                try:
                    for writes, has_error in ((1, False), (1, False), (1, True), (2, False)):
                        seq = drive._publish_steering(.2)
                        drive._wait_for_steering_seq(seq, timeout_s=1)
                        trace = drive.actuation_trace()
                        self.assertEqual(trace["steering_applied_seq"], seq)
                        self.assertEqual(trace["steering_pwm_writes"], writes)
                        self.assertEqual(bool(trace["steering_last_error"]), has_error)
                        self.assertGreaterEqual(trace["steering_applied_t"], trace["steering_submit_t"])
                finally:
                    drive._stop_actuator_writer()

    def test_checked_pull_forward_from_staging_offset(self):
        maneuver = ParkingManeuver(Bay(0.3275, 0.345), "COUNTER", 0.50)
        start = Position(maneuver.stage.x + 0.023, maneuver.stage.y + 0.16, math.pi/2)
        with self.assertRaises(ValueError):
            StagingPath(start, maneuver.stage, -1)
        maneuver._start_staging(start, 1.0, [])
        self.assertEqual(maneuver.leg, "stage_pull_forward")
        self.assertAlmostEqual(maneuver.motion.distance, 0.15)

    def test_physical_guard_blocks_motion(self):
        maneuver = ParkingManeuver(Bay(0.3275, .345), "CLOCK", .5)
        p = Position(maneuver.target.x, -1.45, 0.0)
        command = maneuver.tick(p, 0.0, 0.0, 1.0, True, True, [])
        self.assertEqual(command, (0.0, 0.0, "measured_parking_clearance"))

    def test_stall_brakes_and_retries_same_arc(self):
        maneuver = ParkingManeuver(Bay(0.3275, .345), "CLOCK", .5)
        args = (maneuver.lane, 0.0, 0.0)
        for t in (1.0, 1.1, 1.3, 2.8):
            command = maneuver.tick(*args, t, True, True, [])
        self.assertEqual(command[0], 0.0)
        self.assertEqual(maneuver.last_fault, "entry_no_progress")
        for t in (2.85, 2.92, 3.16):
            command = maneuver.tick(*args, t, True, True, [])
        self.assertLess(command[0], 0.0)
        self.assertEqual(maneuver.leg, "entry")

    def test_optical_is_only_an_actuation_veto(self):
        command = {"actuation_allowed": True, "target_speed_mps": 0.20, "reason": "ok"}
        veto = OpticalVeto.__new__(OpticalVeto)
        veto.require_fresh = False
        veto.status = (0.0, False)
        veto.identity = veto.frame = None
        veto.clearance = math.inf
        observation = {"valid": True, "reference": "rear_axle_midpoint", "age_ms": 10,
                       "heading_deg": 0, "epoch": "a", "calibration_id": "b", "camera": 1}
        self.assertIs(veto_command(command, veto.reason(1)), command)
        for t, y_mm in ((1.0, 100), (1.05, 76)):
            frame = int(t * 1e9)
            veto.observe(dict(observation, position_mm=(1800, y_mm),
                              frame_host_ns=frame, source_pts_ns=frame), t, 0.01)
        inhibited = veto_command(command, veto.reason(1.06))
        self.assertEqual(inhibited["reason"], "external_optical_clearance")
        self.assertFalse(inhibited["actuation_allowed"])
        self.assertTrue(command["actuation_allowed"])

    def test_target_model_command(self):
        with patch.dict(sys.modules, {"gpiod": ModuleType("gpiod")}):
            from robot_core.drivebase import DriveConfig, VelocityController
        ctrl = VelocityController(DriveConfig(speed_controller="target-model"))
        demand = dict(v_cmd=0.15, v_meas=0.24, dt=0.01, allow_static=True, allow_integrate=True,
                      target_accel=-1.4)
        baseline = ctrl.compute(**demand)
        candidate = ctrl.compute(**demand, rolling_model_allowed=True)
        self.assertEqual(ctrl.last_policy, "target-model")
        self.assertGreater(baseline, candidate)
        self.assertGreaterEqual(candidate, 0.0)

    def test_current_motor_coasts_and_brakes_at_distinct_overspeeds(self):
        with patch.dict(sys.modules, {"gpiod": ModuleType("gpiod")}):
            from robot_core.drivebase import DriveBase, DriveConfig, VelocityController
        drive = DriveBase.__new__(DriveBase)
        drive.cfg = DriveConfig(motor_profile="current-drive-brake")
        drive.ctrl = VelocityController(drive.cfg)
        drive._timed_cmd_lock = lambda *_: nullcontext()
        drive._publish_motion = Mock()
        drive._select_velocity_feedback = Mock(return_value=(0.918, "otos_forward", 14.0))
        drive._mode, drive._v_cmd_user, drive.pos_m = "VEL", 0.38, 0.0
        drive._soft_speed_limit_reference_mps = None
        drive._localization_coast = False
        drive._route_controller, drive._route_direction, drive._route_overspeed = None, 0, False
        drive._route_output_mode, drive._submode = None, "NONE"
        drive._runtime_max_command_duty = 0.24
        drive._apply_current_motor_velocity(100.0, 0.01)
        drive._publish_motion.assert_called_once_with("brake", brake_level=1.0)
        self.assertEqual(drive._submode, "OVERSPEED_BRAKE")
        drive._select_velocity_feedback.return_value = (0.50, "otos_forward", 14.0)
        drive._apply_current_motor_velocity(100.01, 0.01)
        drive._publish_motion.assert_called_with("coast")
        self.assertEqual(drive._submode, "OVERSPEED_COAST")
        drive._apply_current_motor_velocity(100.02, 0.01)
        self.assertEqual(drive._publish_motion.call_count, 2)
        drive._select_velocity_feedback.return_value = (0.64, "otos_forward", 14.0)
        drive._apply_current_motor_velocity(100.03, 0.01)
        drive._publish_motion.assert_called_with("brake", brake_level=1.0)
        drive._select_velocity_feedback.return_value = (0.37, "otos_forward", 14.0)
        for tick in range(24):
            drive._apply_current_motor_velocity(100.04 + tick * 0.01, 0.01)
        self.assertGreater(drive._publish_motion.call_args.kwargs["duty"], 0.0)
        self.assertLessEqual(drive._publish_motion.call_args.kwargs["duty"], 0.24)
        drive._v_cmd_user = 0.2810588
        drive._select_velocity_feedback.return_value = (0.3669659, "otos_forward", 14.0)
        drive._apply_current_motor_velocity(100.30, 0.01)
        self.assertFalse(drive._route_overspeed)
        self.assertNotEqual(drive._route_output_mode, "brake")
        drive._select_velocity_feedback.return_value = (0.45, "otos_forward", 14.0)
        drive._apply_current_motor_velocity(100.40, 0.01)
        drive._publish_motion.assert_called_with("coast")
        drive._v_cmd_user = 0.15
        drive._select_velocity_feedback.return_value = (-0.41, "encoder", None)
        drive._apply_current_motor_velocity(101.0, 0.01)
        self.assertEqual(drive._submode, "WAIT_SPEED")
        drive._publish_motion.assert_called_with("brake", brake_level=1.0)
        drive._select_velocity_feedback.return_value = (0.0, "otos_forward", 10.0)
        drive._apply_current_motor_velocity(101.01, 0.01)
        self.assertGreater(drive._publish_motion.call_args.kwargs["duty"], 0.0)

        from robot_core.parking_control import LaneApproachControl
        drive.cfg = replace(drive.cfg, speed_controller="target-model", target_model_max_duty=.40)
        drive._runtime_max_command_duty = 0.40
        drive._route_controller = LaneApproachControl(.70, drive._route_progress)
        drive._route_controller.integral = .045
        loop = drive._route_controller.loop
        state = (loop.target, loop.last_output, loop.integral, drive._route_controller.integral)
        drive._v_cmd_user = .35
        drive._soft_speed_limit_reference_mps = .70
        drive._select_velocity_feedback.return_value = (.686, "otos_forward", 12.)
        drive._apply_current_motor_velocity(101.02, .01)
        drive._publish_motion.assert_called_with("coast")
        self.assertEqual((loop.target, loop.last_output, loop.integral, drive._route_controller.integral), state)
        drive._v_cmd_user = .70
        drive._soft_speed_limit_reference_mps = None
        drive._apply_current_motor_velocity(101.03, .01)
        self.assertEqual(drive._route_output_mode, "drive_brake")
        self.assertEqual(drive._v_cmd_ramped, .70)
        drive.set_target_speed(.70, localization_coast=True)
        state = (loop.target, loop.last_output, loop.integral, drive._route_controller.integral)
        drive._apply_current_motor_velocity(101.04, .01)
        drive._publish_motion.assert_called_with("coast")
        self.assertEqual(drive._submode, "LIDAR_AGE_COAST")
        self.assertEqual((loop.target, loop.last_output, loop.integral, drive._route_controller.integral), state)
        drive.set_target_speed(.70)
        drive._apply_current_motor_velocity(101.05, .01)
        self.assertEqual(drive._route_output_mode, "drive_brake")
        self.assertGreaterEqual(drive._publish_motion.call_args.kwargs["duty"], .34)
        drive._v_cmd_user = .35
        drive._soft_speed_limit_reference_mps = .70
        for tick in range(20):
            drive._apply_current_motor_velocity(101.04+tick*.01, .01)
            self.assertEqual(drive._route_output_mode, "coast")
        drive._select_velocity_feedback.return_value = (.34, "otos_forward", 12.)
        drive._apply_current_motor_velocity(101.24, .01)
        self.assertEqual(drive._v_cmd_ramped, .35)
        drive._select_velocity_feedback.return_value = (1.00, "otos_forward", 12.)
        drive._apply_current_motor_velocity(101.25, .01)
        self.assertEqual(drive._route_output_mode, "brake")

    def test_recorded_stop_can_realign_before_entry(self):
        bay = Bay.from_args(parse_args([]))
        stopped = Position(1.8979-1.5, 0.5382-1.5, math.radians(-31.78))
        maneuver = ParkingManeuver(bay, "COUNTER", 0.50)
        maneuver.tick(stopped, 0.0, 0.0, 100.0, True, True, [])
        maneuver.tick(stopped, 0.0, 0.0, 100.08, True, True, [])
        self.assertEqual(maneuver.leg, "lane_realign")
        self.assertEqual(maneuver.motion.gear, 1)
        end = maneuver.motion.end
        maneuver.tick(end, 0.0, 0.0, 100.3, True, True, [])
        maneuver.tick(end, 0.0, 0.0, 100.4, True, True, [])
        maneuver.tick(end, 0.0, 0.0, 100.48, True, True, [])
        self.assertEqual(maneuver.leg, "lane_adjust")
        self.assertEqual(maneuver.motion.gear, -1)
        obstacle = (end.x+0.19, end.y+0.02, 0.025)
        blocked = ParkingManeuver(bay, "COUNTER", 0.50)
        blocked.tick(stopped, 0.0, 0.0, 101.0, True, True, [obstacle])
        blocked.tick(stopped, 0.0, 0.0, 101.08, True, True, [obstacle])
        self.assertIsNone(blocked.motion)

    def test_midpoint_translation_in_native_scan_path(self):
        args = parse_args(["--no-lidar-axis-correction-heading", "--competition-localization", "midpoint-xy"])
        shared = SharedTelemetry(100, Pose(), 1.0)
        shared.initial_localization = {"enabled": False, "status": "locked"}
        correction = LidarDriftCorrector(args, shared)
        clock = 100.0
        empty = np.zeros((0, 2))

        def sweep(stamp, x_error, y_error):
            reference_local = Pose(t=stamp, x=0.3, y=-1.0, vx=0.3)
            # Use a different position at receipt to detect applying the scan
            # against the current axle pose instead of the historical midpoint.
            shared.otos = Pose(t=clock, x=0.33, y=-1.0, vx=0.3)
            reference = local_to_display_pose(reference_local, shared.anchor)
            scan = ScanSnapshot(t=stamp, reference_local_pose=reference_local, reference_pose=reference)
            walls = tuple(WallObservation(name, axis, "outer", 40, 0.40, error, 0.002, 0.95, used_for_xy=True)
                          for name, axis, error in (("outer_right", "x", x_error), ("outer_lower", "y", y_error)))
            estimate = LidarPoseEstimate(valid=True, x=reference.x+x_error, y=reference.y+y_error,
                                         h=0.0, confidence=0.95, wall_observations=walls)
            correction.update_with_precomputed(scan, estimate, empty, empty, reference)

        try:
            with patch("robot_core.perception.time.monotonic", side_effect=lambda: clock):
                sweep(99.95, 0.012, 0.012)
                self.assertAlmostEqual(shared.anchor.x, 0.0)
                clock += 0.0275
                self.assertAlmostEqual(shared.anchor.x, 0.001)
                clock += 0.0425
                sweep(100.02, 0.010, -0.012)
                status = shared.snapshot()[-1]
                self.assertTrue(status["midpoint_xy_confirmed_x"])
                self.assertFalse(status["midpoint_xy_confirmed_y"])
                self.assertAlmostEqual(status["last_step_x"], 0.005)
                self.assertAlmostEqual(status["last_step_y"], -0.002)
                target = shared.midpoint_translation.target
                sweep(100.02, -0.03, -0.03)
                self.assertEqual(shared.midpoint_translation.target, target)
                clock += 0.055
                display = local_to_display_pose(shared.otos, shared.anchor)
                self.assertAlmostEqual(display.x, 0.337)
                self.assertAlmostEqual(display.vx, 0.30)
                shared.set_anchor(Pose(x=0.40), "lidar_initial_refined")
                self.assertAlmostEqual(shared.anchor.x, 0.40)
                self.assertEqual(shared.midpoint_translation.target, (0.0, 0.0))
        finally:
            correction.close()

    def test_live_command_timestamp_and_stale_brake(self):
        args = parse_args([])
        shared = SharedTelemetry(100, Pose(), 1.0)
        with patch("robot_core.perception.time.monotonic", return_value=100.025):
            shared.drive_deadman_active_until = 101.0
            shared._publish_drive_preview_locked({"t": 100.0, "enabled": True, "preview_only": True,
                                                   "reason": "ok", "target_speed_mps": 0.4, "neutral_stop": True})
            self.assertEqual(shared.drive_command_for_actuation(args, 100.03)["published_t"], 100.025)
            stale = shared.drive_command_for_actuation(args, 100.0 + args.drive_control_command_timeout_s + 0.01)
            self.assertFalse(stale["actuation_allowed"])
            self.assertTrue(stale["brake"])
            self.assertFalse(stale["neutral_stop"])
            self.assertEqual(stale["reason"], "stale_command")

    def test_early_navigation_age_cap_coasts_and_preserves_expiry(self):
        args = parse_args([])
        shared = SharedTelemetry(100, Pose(), 1.0)
        with patch("robot_core.perception.time.monotonic", return_value=100.025):
            shared.drive_deadman_active_until = 101.
            shared._publish_drive_preview_locked(dict(t=100., enabled=True, preview_only=True,
                reason="ok", source="navigation", target_speed_mps=1.35, raw_target_speed_mps=1.35))
            aged = shared.drive_command_for_actuation(args, 100.09)
            self.assertTrue(aged["actuation_allowed"])
            self.assertEqual(aged["target_speed_mps"], .70)
            self.assertEqual(aged["soft_speed_limit_reference_mps"], 1.35)
            stale = shared.drive_command_for_actuation(args, 100. + args.drive_control_command_timeout_s + .01)
            self.assertFalse(stale["actuation_allowed"])
            self.assertTrue(stale["brake"])
            self.assertEqual(stale["reason"], "stale_command")


if __name__ == "__main__":
    unittest.main()
