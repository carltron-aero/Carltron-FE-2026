"""Offline cases for the International Final startup, signs and localization."""

import math
import json
import os
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'prod'))
from robot_core.international_rules import StartButton, sign_height_class, sign_passing_color
from robot_core.international_start import classify_start
from robot_core.competition_parking import Bay, Position, _rect_gap
from robot_core.navigation_global import (reset_competition_navigation, _bottom_first_gate_status, _build_global_waypoints, _project_to_direction,
                                          _sample_fixed_waypoint_route, _start_section_obstacle_slot_allowed)
from robot_core.perception import (LidarPoseEstimate, LidarScanInput, Pose, RobotPerception, arbitrate_obstacle_section_candidates, estimate_runtime_lidar_pose, obstacle_slots, parse_args,
                                   obstacle_slot_allowed_by_start_section_rule, parking_x_bounds)

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools' / 'measurement'))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools' / 'localization'))
from curve_shadow import ShadowFusion


class OTOSTravelQualification(unittest.TestCase):
    def test_delayed_map_age_gates_and_recovery(self):
        fusion = ShadowFusion(SimpleNamespace(t=1.), [1., 1., 0.])
        fusion.snapshot = dict(row=[1.20, 1., 1., 0., .60, 0., 0., 1.20], last_source=1.20,
                               last_map=1.02, xy_sigma_m=.101, otos_map_travel_m=.105,
                               map_unapplied_m=.01, translation_quality=dict(translation_used=True), map_support=[])
        with self.assertRaisesRegex(ValueError, 'covariance'):
            fusion.control_sample(1.21)
        self.assertEqual(fusion.control_sample(1.21, allow_otos_travel=True).otos_travel_mode, 'relative')
        fusion.snapshot['otos_map_travel_m'] = .201
        self.assertEqual(fusion.control_sample(1.21, allow_otos_travel=True).otos_travel_mode, 'relative')
        fusion.snapshot['last_map'] = 1.0
        self.assertEqual(fusion.control_sample(1.21, allow_otos_travel=True).otos_travel_mode, 'slow')
        fusion.snapshot['last_map'] = .90
        with self.assertRaisesRegex(ValueError, 'map support stale'):
            fusion.control_sample(1.21, allow_otos_travel=True)
        fusion.snapshot.update(last_map=1.17, xy_sigma_m=.035, otos_map_travel_m=.02)
        self.assertEqual(fusion.control_sample(1.21, allow_otos_travel=True).otos_travel_mode, '')
        for updates in (dict(map_unapplied_m=.05), dict(last_source=1.14),
                        dict(translation_quality=dict(translation_used=False))):
            with self.subTest(updates=updates):
                original = fusion.snapshot.copy()
                fusion.snapshot.update(xy_sigma_m=.101, **updates)
                with self.assertRaisesRegex(ValueError, 'covariance'):
                    fusion.control_sample(1.21, allow_otos_travel=True)
                fusion.snapshot = original


def scan_field(x, y, heading, args, bay, width=1.0, turns=0):
    """Raycast official outer geometry, rectangular inner walls and optional bay."""
    angle = turns * math.pi / 2
    rotation = np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])
    origin = rotation @ [x + args.lidar_offset_x * math.cos(heading), y + args.lidar_offset_x * math.sin(heading)]
    bearings = np.linspace(-math.pi, math.pi, 1080, endpoint=False)
    directions = np.column_stack((np.cos(bearings + heading + angle), np.sin(bearings + heading + angle)))
    inner_y = -1.5 + width
    segments = [((-1.5, -1.5), (1.5, -1.5)), ((1.5, -1.5), (1.5, 1.5)),
                ((1.5, 1.5), (-1.5, 1.5)), ((-1.5, 1.5), (-1.5, -1.5)),
                ((-.5, inner_y), (.5, inner_y)), ((.5, inner_y), (.5, .5)),
                ((.5, .5), (-.5, .5)), ((-.5, .5), (-.5, inner_y))]
    if bay:
        for edge in parking_x_bounds(args, 0.0):
            segments.append(((edge, -1.5), (edge, -1.5 + args.parking_wall_length_m)))
    distances = np.full(len(bearings), np.inf)
    for a, b in segments:
        a, b = rotation @ a, rotation @ b
        axis = np.argmin(abs(a-b))
        with np.errstate(divide='ignore', invalid='ignore'):
            travel = (a[axis] - origin[axis]) / directions[:, axis]
            across = origin[1-axis] + travel * directions[:, 1-axis]
        lo, hi = sorted((a[1-axis], b[1-axis]))
        hit = (travel >= .06) & (across >= lo-1e-9) & (across <= hi+1e-9)
        distances[hit] = np.minimum(travel[hit], distances[hit])
    keep = np.isfinite(distances) & (abs(bearings) < math.radians(173))
    return distances[keep, None] * np.column_stack((np.cos(bearings[keep]), np.sin(bearings[keep])))


class InternationalCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.args = parse_args([])

    def test_competition_uses_the_physical_otos_mount(self):
        args = self.args
        self.assertEqual(args.otos_mount_profile_id, "otos-spare-h20-r180-straight-cal-v50")
        self.assertAlmostEqual(args.otos_offset_h, .9)
        self.assertAlmostEqual(args.otos_offset_x, .1577)
        self.assertAlmostEqual(args.otos_offset_y, -.0161)
        self.assertAlmostEqual(args.linear_scalar, .993)
        self.assertAlmostEqual(args.angular_scalar, 1.)
        self.assertAlmostEqual(parse_args(["--otos-offset-h", "2.0"]).otos_offset_h, 2.)

    def test_midpoint_runtime_does_not_repeat_the_legacy_wall_fit(self):
        with patch("robot_core.perception.estimate_lidar_pose") as legacy:
            estimate, matched, rejected = estimate_runtime_lidar_pose(np.zeros((3, 2)), Pose(t=1.0), self.args)
            self.assertFalse(estimate.valid)
            self.assertEqual(estimate.reason, "v98_midpoint_map_worker")
            self.assertEqual(len(matched) + len(rejected), 0)
            legacy.assert_not_called()

    def test_rotated_open_starts(self):
        for side in range(4):
            for h in (0, math.pi):
                for width, y in ((.50, -1.25), (1., -1.27), (1., -1.01), (1., -.73)):
                    with self.subTest(side=side, heading=h, width=width, y=y):
                        x = -.22 if h == 0 else .24
                        points = scan_field(x, y, h+.08, self.args, False, width, side)
                        start = classify_start([points]*3, self.args, *parking_x_bounds(self.args, 0.0))
                        self.assertIsNotNone(start)
                        self.assertEqual(start['mode'], 'free')
                        self.assertEqual(start['direction'], 'COUNTER' if h == 0 else 'CLOCK')
                        self.assertAlmostEqual(start['x'], x, delta=.035)
                        self.assertAlmostEqual(start['y'], y, delta=.035)

    def test_two_obstacle_start_modes(self):
        for h, x in ((0., .208), (math.pi, .44)):
            for y in (-1.391, -1.04):
                with self.subTest(heading=h, y=y):
                    points = scan_field(x, y, h, self.args, True)
                    start = classify_start([points]*3, self.args, *parking_x_bounds(self.args, 0.0))
                    self.assertIsNotNone(start)
                    self.assertEqual(start['mode'], 'obstacle')
                    self.assertEqual(start['in_bay'], y < -1.3)
                    self.assertAlmostEqual(start['x'], x, delta=.05)
                    self.assertAlmostEqual(start['y'], y, delta=.045)

    def test_startup_discards_evidence_after_motion_and_can_classify_again_at_rest(self):
        from robot_core.perception import InitialLidarLocalizer, SharedTelemetry
        args = parse_args(["--race-mode", "auto", "--competition-localization", "v98"])
        shared = SharedTelemetry(100, Pose(), 1.)
        localizer = InitialLidarLocalizer(args, shared)
        cloud = scan_field(.208, -1.391, 0., args, True)
        now = 100.
        with patch("robot_core.perception.time.monotonic", side_effect=lambda: now):
            for step in range(args.startup_auto_scans-1):
                now += .067
                shared.otos = Pose(t=now, x=.2, y=.3, h=179.9)
                localizer.add_scan(cloud, local_pose_at_scan=shared.otos)
            # A delayed frame and a newer stationary reading can straddle a displacement.
            old = shared.otos
            now += .067
            shared.otos = Pose(t=now, x=.23, y=.3, h=-180.)
            localizer.add_scan(cloud, local_pose_at_scan=old)
            self.assertFalse(localizer.done)
            self.assertEqual(localizer.scans, [])
            self.assertEqual(shared.initial_localization['reason'], 'waiting_stationary_start')
            # Motion during the final refinement also invalidates the provisional fix.
            localizer._begin_startup_refinement(Pose(x=.2,y=-1.), .8, "test", {})
            now += .067
            shared.otos = Pose(t=now, x=.23, y=.3, vx=.15)
            localizer.add_scan(cloud)
            self.assertFalse(localizer.refining)
            self.assertFalse(localizer.done)
            for step in range(args.startup_auto_scans):
                now += .067
                shared.otos = Pose(t=now, x=.23, y=.3, h=179.9 if step%2 else -179.9)
                localizer.add_scan(cloud, local_pose_at_scan=shared.otos)
            self.assertTrue(localizer.done)
            self.assertEqual(shared.initial_localization['parking_decision'], 'PARK_COUNTER')

    def test_parking_straight_excludes_only_three_outer_slots(self):
        for direction in ('CLOCK', 'COUNTER'):
            for slot in obstacle_slots(self.args):
                allowed = slot['section'] != 'bottom' or slot['row_m'] != .40
                self.assertEqual(obstacle_slot_allowed_by_start_section_rule(slot, self.args, direction), allowed)
                self.assertEqual(_start_section_obstacle_slot_allowed(slot, direction, self.args), allowed)

    def test_lap_boundary_and_attempt_clock(self):
        for direction, sign, heading in (('CLOCK', 1, 180), ('COUNTER', -1, 0)):
            for distance, crossed in ((.02, False), (.09, True)):
                pose = Pose(x=sign * (.50-distance), y=-1.25, h=heading)
                route = _project_to_direction(pose.x, pose.y, pose.h, direction)
                self.assertEqual(_bottom_first_gate_status(route, .10, pose=pose)['first_gate_passed'], crossed)
        args = parse_args(['--no-camera-color', '--no-lidar-scan-debug-log', '--no-obstacle-slot-debug-log'])
        owner = RobotPerception(args)
        try:
            start = dict(enabled=True, drive_logic_allowed=True, trigger_t=time.monotonic()-180.1)
            with patch.object(owner, '_competition_state', return_value=start):
                owner.update_control_preview()
            command = owner.shared.get_drive_command_preview()
            self.assertTrue(command['brake'])
            self.assertEqual(command['reason'], 'competition_time_limit')
        finally:
            owner.close()

    def test_official_run_uses_same_onboard_runtime_without_lab_inputs(self):
        args = parse_args(['--official-run'])
        self.assertEqual(args.competition_localization, 'v98')
        self.assertEqual(args.deadman_source, 'physical')
        self.assertFalse(args.web_portal)
        self.assertFalse(args.reset_tracking)
        with patch('sys.stderr'), self.assertRaises(SystemExit):
            parse_args(['--official-run', '--deadman-source', 'web'])
        button = StartButton()
        self.assertEqual([button.observe(level) for level in (True, True, False, True, False, True, True, False)],
                         [False, False, False, False, False, False, True, True])

    def test_default_open_route_clears_largest_inner_rectangle(self):
        args = parse_args(['--race-mode', 'free'])
        for direction in ('CLOCK', 'COUNTER'):
            waypoints = _build_global_waypoints(direction, [], args)
            route = _project_to_direction(0.0, -1.25, 0.0, direction)
            loop, clear, _, warnings = _sample_fixed_waypoint_route(waypoints + waypoints[:1], route, [], args)
            self.assertTrue(clear, warnings)
            for point in loop:
                body = Bay.outline(Position(point['x'], point['y'], math.radians(point['heading_deg'])))
                self.assertGreater(_rect_gap(body, -1.0, 1.0, -1.0, 1.0), .04)
                self.assertGreater(1.5 - max(max(abs(x), abs(y)) for x, y in body), .04)

    def test_live_capture_replay_preserves_decision_profile_and_has_no_drive_outputs(self):
        from competition_integration_run import competition_args
        from competition_sensor_replay import recorded_mission_options
        recorded = dict(bay_start=True, live_mission=True, virtual_layout=None, actuation_hz=100.)
        archived = recorded_mission_options(recorded)
        argv = competition_args("", Path("run/robot"), False, "", **archived)
        argv.remove("--no-competition-start-gate")
        with patch("sys.platform", "linux"):
            args = parse_args(argv, memory_only_replay=True)
            self.assertTrue(args.direct_competition_control and args.startup_auto_classifier)
            self.assertTrue(args.native_map_clock and args.navigation_color_confirmation_stop)
            self.assertEqual(args.navigation_middle_gate_lead_m, .15)
            self.assertIsNone(args.resume_completed_laps)
            self.assertFalse(args.enable_drive_control or args.lab_virtual_obstacles or args.external_optical_url)
            from contextlib import redirect_stderr
            from io import StringIO
            with redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                parse_args([*argv, "--enable-drive-control"], memory_only_replay=True)
        older = recorded_mission_options(dict(bay_start=True, virtual_layout="bay-green"))
        self.assertNotIn("live_mission", older)
        self.assertIn("--lab-virtual-obstacles", competition_args("", Path("run/robot"), False, "", **older))
        comparison = recorded_mission_options(older, exercise_live_discovery=True)
        self.assertTrue(comparison["live_mission"])
        self.assertIsNone(comparison["virtual_layout"])
        self.assertEqual(older["virtual_layout"], "bay-green")
        with self.assertRaises(ValueError):
            recorded_mission_options(recorded, exercise_live_discovery=True)

    def test_supervised_live_mission_preserves_autonomous_start_and_confirmations(self):
        from competition_integration_run import bay_start_pose, competition_args
        with patch('sys.platform', 'linux'):
            official = parse_args(['--official-run', '--direct-competition-control'])
            for drive in (True, False):
                argv = competition_args(Path('key'), Path('run/robot'), drive, 'http://localhost',
                                        bay_start=True, live_mission=True)
                args = parse_args([*argv, '--lab-terminal-control-fd', '10'])
                for key in ('race_mode', 'navigation_direction', 'startup_auto_classifier',
                            'navigation_color_confirmation_stop', 'navigation_corner_observation_stop',
                            'lab_virtual_obstacles', 'resume_completed_laps', 'lab_rolling_bay_exit',
                            'drivebase_speed_controller', 'drive_control_rate', 'motion_process', 'direct_lidar'):
                    self.assertEqual(getattr(args, key), getattr(official, key), key)
                self.assertEqual(args.enable_drive_control, drive)
            recorded = competition_args(Path('key'), Path('run/robot'), False, 'http://localhost',
                                        bay_start=True, live_mission=True, record_onboard_camera=True)
            self.assertEqual(Path(recorded[recorded.index('--sign-timing-log')+1]), Path('run/sign-decisions.jsonl'))
        for x, heading in ((1725.5, 0), (1929.5, -180)):
            pose = dict(valid=True, stationary=True, reference='rear_axle_midpoint',
                        position_mm=[x, 115.], heading_deg=heading)
            self.assertTrue(bay_start_pose(pose, live_mission=True))
            self.assertEqual(bay_start_pose(pose), heading == 0)
            self.assertFalse(bay_start_pose(dict(pose, heading_deg=heading+180), live_mission=True))
        with self.assertRaises(ValueError):
            competition_args(None, Path('run/robot'), False, '', bay_start=True, live_mission=True, virtual_layout='clear')

    def test_opposite_end_candidates_both_survive(self):
        for section in ('left', 'right', 'top', 'bottom'):
            slots = [dict(slot, current=True, confidence=.95 if slot['id'].endswith(('_0', '_100')) else .6)
                     for slot in obstacle_slots(self.args) if slot['section'] == section and slot['row_m'] == .60]
            arbitrate_obstacle_section_candidates(slots, set())
            self.assertEqual({slot['id'] for slot in slots if slot['current']},
                             {f'{section}_60_0', f'{section}_60_100'})

    def test_modified_sign_color_and_ambiguous_height(self):
        for height, expected in ((.05, 'GREEN'), (.10, 'RED'), (.15, 'GREEN')):
            self.assertEqual(sign_passing_color('RED', sign_height_class(height, .008)), expected)
        self.assertIsNone(sign_height_class(.075, .009))
        self.assertIsNone(sign_passing_color('RED', 50, first_sign=True))

    def test_depth_only_sign_reaches_production_planner_input(self):
        args = parse_args(['--no-camera-color', '--no-competition-start-gate', '--no-lidar-scan-debug-log',
                           '--no-obstacle-slot-debug-log', '--require-sign-height'])
        owner = RobotPerception(args)
        try:
            now = time.monotonic()
            self.assertFalse(owner.observe_sign_height('bottom_40_50', now-.10, .05, .008, 'RED'))
            self.assertTrue(owner.observe_sign_height('bottom_60_50', now-.10, .05, .008, 'RED'))
            self.assertEqual(owner._navigation_signs([]), [])
            self.assertFalse(owner.observe_sign_height('bottom_60_50', now-.10, .05, .008, 'RED'))
            self.assertTrue(owner.observe_sign_height('bottom_60_50', now-.03, .05, .008, 'RED'))
            [sign] = owner._navigation_signs([])
            self.assertEqual((sign['known_color'], sign['sign_height_mm']), ('GREEN', 50))
            self.assertTrue(sign['known'])
        finally:
            owner.close()

    def test_live_discovery_from_offset_pose_replaces_the_previous_lane(self):
        for color in ('RED', 'GREEN'):
            with self.subTest(color=color):
                self.exercise_live_discovery(color)

    def test_late_pass_side_change_reverses_then_replans_from_new_pose(self):
        self.exercise_live_discovery('GREEN', close=True)

    def test_lidar_cluster_and_timestamped_camera_pixels_select_the_passing_lane(self):
        # Only frame acquisition is replaced. Use the Pi classifier including its OpenCV conversions.
        try:
            from robot_core.cammanager import CamManager, _MaskCache
        except ModuleNotFoundError as exc:
            if exc.name not in ('cv2', 'libcamera'):
                raise
            self.skipTest(f'Pi image bindings unavailable: {exc.name}')
        from robot_core.perception import CameraColorAnalyzer, ScanSnapshot, update_runtime_from_scan
        args = parse_args(['--no-camera-color', '--no-camera-color-debug-log', '--no-lidar-scan-debug-log',
                           '--no-obstacle-slot-debug-log', '--no-initial-localization', '--no-competition-start-gate',
                           '--race-mode', 'obstacle', '--navigation-direction', 'counter', '--start-x', '0',
                           '--start-y', '0', '--start-h', '0', '--competition-localization', 'native-anchor'])
        for color, lane in [('RED', 'outer_pass'), ('GREEN', 'inner_tight')]:
            with self.subTest(color=color):
                reset_competition_navigation()
                camera = CameraColorAnalyzer(args)
                # The real frame receiver and debug image writer are unnecessary for this pixel fixture.
                buffer = CamManager.__new__(CamManager)
                buffer._buf_lock = threading.Lock()
                buffer._mask_cache = _MaskCache()
                buffer._debug_saved = buffer.debug_max_previews = 0
                camera.enabled = True
                camera.mgr = SimpleNamespace(analyze_patch_at_time=buffer.analyze_patch_at_time, close=lambda: None)
                # Choose the synchronous analysis interface to test each beam timestamp deterministically.
                camera.enqueue_cluster = None
                sign_id = 'right_60_50'
                pose = Pose(x=.9, y=-.42, h=90.)
                field_offsets = np.linspace(-.018, .018, 36)
                cloud = np.column_stack((np.full(36, .42 - .0975), -field_offsets))
                walls = scan_field(pose.x, pose.y, math.radians(pose.h), args, True)
                bearings = np.abs(np.arctan2(walls[:, 1], walls[:, 0]))
                clear = (bearings > math.atan2(.018, .42 - .0975)) | (walls[:, 0] < .42 - .0975)
                with_sign = np.vstack((walls[clear], cloud))
                # Head-on LiDAR returns project onto the upper arc of the 1100px annular image.
                # Give both the opposite image region and the earlier frame the conflicting colour.
                target, other = ((82, 90, 205), (132, 72, 60))
                if color == 'GREEN':
                    target, other = other, target
                planes = []
                old_planes = []
                uncolored = []
                for channel, size in enumerate((1100, 550, 550)):
                    original = np.full((size, size), other[channel], dtype=np.uint8)
                    current = original.copy()
                    current[:size//8, size*2//5:size*3//5] = target[channel]
                    planes.append(current)
                    old_planes.append(original)
                    uncolored.append(np.full_like(current, 128))
                clock = 100.
                with patch('robot_core.perception.time.monotonic', side_effect=lambda: clock):
                    owner = RobotPerception(args, color_analyzer=camera)
                    try:
                        owner.shared.initial_localization.update(enabled=False, status='locked')
                        holds = []
                        for index in range(19):
                            clock += .066
                            pose.t = clock
                            owner.shared.otos = pose
                            owner.shared.drive_deadman_active_until = clock + .15
                            beam_time = clock - .04
                            frame_ns = round((beam_time + .03) * 1e9)
                            buffer.frame_buffer = [(frame_ns - 33000000, *old_planes),
                                                   (frame_ns, *(planes if index >= 5 else uncolored))]
                            points = with_sign if index else walls
                            scan = ScanSnapshot(t=beam_time, start_t=beam_time-.03, end_t=beam_time+.03,
                                                points_lidar=points, point_times=np.full(len(points), beam_time),
                                                points_field=None, reference_pose=pose, timestamp_source='synthetic')
                            owner.shared.update_scan(scan)
                            update_runtime_from_scan(owner.shared, args, camera)
                            result = owner.update_control_preview()
                            holds.append(result['navigation'].get('hold', False))
                            if index == 0:
                                self.assertNotIn(sign_id, owner.shared.known_obstacle_slots)
                            if index > 15 and owner.shared.known_obstacle_colors.get(sign_id) == color:
                                break
                        self.assertIn(sign_id, owner.shared.known_obstacle_slots)
                        self.assertEqual(owner.shared.known_obstacle_colors.get(sign_id), color)
                        self.assertIn(True, holds)
                        gate = next(g for g in result['navigation']['gate_decisions']
                                    if g['section'] == 'right' and g['gate_idx'] == 1)
                        self.assertEqual(gate['lane_name'], lane)
                    finally:
                        owner.close()
                        reset_competition_navigation()

    def test_close_color_change_without_a_clear_reverse_sweep(self):
        self.exercise_live_discovery('GREEN', close=True, obstructed=True)

    def test_unresolved_height_cannot_turn_a_color_timeout_into_a_passing_decision(self):
        self.exercise_live_discovery('RED', delayed_height=True)

    def exercise_live_discovery(self, color, close=False, obstructed=False, delayed_height=False):
        reset_competition_navigation()
        args = parse_args(['--no-camera-color', '--no-lidar-scan-debug-log', '--no-obstacle-slot-debug-log',
                           '--no-initial-localization', '--no-competition-start-gate',
                           '--race-mode', 'obstacle', '--navigation-direction', 'counter',
                           '--start-x', '0', '--start-y', '0', '--start-h', '0',
                           '--competition-localization', 'v98', '--navigation-fast-steering',
                           *(['--require-sign-height'] if delayed_height else [])])
        self.assertFalse(args.lab_virtual_obstacles)
        self.assertIsNone(args.resume_completed_laps)
        slot = next(s for s in obstacle_slots(args) if s['id'] == 'right_60_50')
        observation = dict(slot, current=True, known=True, confidence=.95, recent_votes=7)
        clock = 100.
        pose = Pose(x=1.11 if close and not obstructed else .98, y=-.19 if close else -.42, h=84.)
        fit = LidarPoseEstimate(valid=True, confidence=1., x=pose.x, y=pose.y, h=pose.h)
        empty = np.empty((0, 2))
        with patch('robot_core.perception.time.monotonic', side_effect=lambda: clock), patch('robot_core.perception.CompetitionEstimator'):
            owner = RobotPerception(args)
            owner.competition_estimator.close.return_value = None
            owner.competition_estimator.sample.side_effect = lambda now, **kwargs: pose
            owner.competition_estimator.worker.quality_snapshot.return_value = {'translation_used': True}
            def tick(observations):
                nonlocal clock
                clock += .065
                pose.t = clock
                owner.shared.otos = pose
                owner.shared.drive_deadman_active_until = clock + .2
                owner.shared.update_runtime_perception(pose, fit, observations, empty, empty, empty, clock)
                return owner.update_control_preview()
            try:
                owner.shared.initial_localization.update(enabled=False, status='locked')
                first = tick([])
                hold = tick([observation])
                self.assertTrue(hold['navigation']['hold'], hold['navigation']['hold_reason'])
                self.assertTrue(hold['drive_command']['brake'])
                self.assertIsNone(owner.shared.navigation_steering_reference)
                if delayed_height:
                    for _ in range(85):  # Longer than the complete color-vote timeout.
                        observed = tick([observation])
                        self.assertTrue(observed['drive_command']['brake'])
                        self.assertNotIn(slot['id'], owner.shared.known_obstacle_colors)
                    self.assertTrue(owner.observe_sign_height(slot['id'], clock-.12, .05, .006))
                    self.assertTrue(owner.observe_sign_height(slot['id'], clock-.04, .05, .006))
                events = []
                commands = []
                for i in range(10):
                    events.append(dict(real_measurement=True, measurement_id=str(i), label=color,
                                       request_t=clock+.005, result_t=clock+.045, age_ms=5., confidence=.96))
                    commands.append(tick([dict(observation, color_measurements=list(events))])['drive_command'])
                self.assertEqual(owner.shared.known_obstacle_colors.get(slot['id']), color)
                if obstructed:
                    self.assertEqual(commands[-1]['reason'], 'close_color_recovery_safety_suppressed')
                    self.assertTrue(commands[-1]['brake'])
                    self.assertTrue(owner.shared.close_color_recovery['safety_limiting_reason'])
                    self.assertFalse(any(c['target_speed_mps'] < 0 for c in commands))
                    for _ in range(4):
                        held = tick([dict(observation, known_color=color, color_measurements=events)])
                        self.assertEqual(held['drive_command']['reason'], 'close_color_recovery_safety_suppressed')
                        self.assertTrue(held['drive_command']['brake'])
                    # A new qualified pose with sufficient space permits the same pending maneuver.
                    pose.x = fit.x = 1.11
                    retry = tick([dict(observation, known_color=color, color_measurements=events)])
                    self.assertLess(retry['drive_command']['target_speed_mps'], 0.)
                    return
                if close:
                    self.assertTrue(any(c['reason'] == 'close_color_recovery' and c['target_speed_mps'] < 0.
                                        for c in commands), [c['reason'] for c in commands])
                    for i in range(10, 95):
                        command = commands[-1]
                        pose.vx = pose.vy = 0.
                        if command['target_speed_mps'] < 0:
                            pose.vx = command['target_speed_mps'] * math.cos(math.radians(pose.h))
                            pose.vy = command['target_speed_mps'] * math.sin(math.radians(pose.h))
                            pose.x += .065 * pose.vx
                            pose.y += .065 * pose.vy
                            fit.x, fit.y = pose.x, pose.y
                        events.append(dict(real_measurement=True, measurement_id=str(i), label=color,
                                           request_t=clock+.005, result_t=clock+.045, age_ms=5., confidence=.96))
                        commands.append(tick([dict(observation, known_color=owner.shared.known_obstacle_colors.get(slot['id'], ''),
                                                   color_measurements=events[-16:])])['drive_command'])
                        if commands[-1]['source'] == 'navigation' and commands[-1]['target_speed_mps'] > 0:
                            break
                    self.assertTrue(any(c['reason'] == 'close_color_recovery_done' and c['brake'] for c in commands))
                    self.assertEqual(commands[-1]['source'], 'navigation')
                    self.assertGreater(commands[-1]['target_speed_mps'], 0.,
                                       (pose, [(c['reason'], c['source']) for c in commands[-5:]],
                                        owner.update_control_preview()['navigation']['blocked_reason']))
                nav = owner.update_control_preview()['navigation']
                self.assertNotEqual(first['navigation']['path'], nav['path'])
                self.assertFalse(nav['hold'], nav['hold_reason'])
                gate = next(g for g in nav['gate_decisions'] if g['section'] == 'right' and g['gate_idx'] == 1)
                passing_color = sign_passing_color(color, 50) if delayed_height else color
                self.assertEqual(gate['lane_name'], 'outer_pass' if passing_color == 'RED' else 'inner_tight')
            finally:
                owner.close()
                reset_competition_navigation()

    @unittest.skipUnless(os.environ.get('CARLTRON_COMPETITION_REPLAY'), 'requires a saved native-input fixture')
    def test_packaged_v98_uses_saved_native_inputs(self):
        fixture = json.loads(Path(os.environ['CARLTRON_COMPETITION_REPLAY']).read_text(encoding='utf-8'))
        x, y, heading = fixture['pose']
        args = parse_args(['--no-camera-color', '--no-competition-start-gate', '--no-initial-localization',
                           '--record-control-odometry',
                           '--no-lidar-processing-worker-process', '--no-lidar-scan-debug-log',
                           '--no-obstacle-slot-debug-log', '--race-mode', 'obstacle',
                           '--start-x', str(x-1.5), '--start-y', str(y-1.5), '--start-h', str(math.degrees(heading))])
        owner = RobotPerception(args)
        fused = owner.competition_estimator
        try:
            self.assertEqual(args.competition_localization, 'v98')
            owner.shared.initial_localization.update(enabled=False, status='locked')
            owner.shared.otos = Pose(t=time.monotonic())
            pending = owner.update_control_preview()
            self.assertTrue(pending['drive_command']['brake'])
            self.assertTrue(fused.ready.wait(12))
            self.assertIsNotNone(fused.worker, fused.error)
            map_process = fused.worker.map_worker.process
            # Deliver the saved native measurements at their original cadence.
            epoch = time.monotonic() + .10
            ready = lost = recovered = False
            reasons = set()
            for elapsed, kind, value in fixture['events']:
                while (delay := epoch + elapsed - time.monotonic()) > 0:
                    time.sleep(min(.01, delay))
                lost_window = 2.4 <= elapsed < 3.0
                if kind == 0:
                    fields = {key: value[key] for key in ('x','y','h','vx','vy','vh')}
                    status = (value.get('otos_status_raw') or 0) | (2 if lost_window else 0)
                    pose = Pose(t=epoch + value['t'], **fields, otos_status_raw=status)
                    owner.update_otos(pose)
                else:
                    received = epoch + value['received']
                    ros_epoch = 1_000_000.0  # Fixture stores header and ROS-now relative to receipt.
                    scan = LidarScanInput(tuple(np.asarray(value['ranges'], dtype=float)), value['angle_min'], value['angle_increment'],
                                          value['range_min'], value['range_max'], time_increment=value['time_increment'],
                                          header_stamp_s=ros_epoch + value['stamp'], ros_now_s=ros_epoch + value['ros_now'], receive_t=received)
                    owner.process_lidar_scan(scan)
                    if elapsed < .8:
                        continue
                    row = owner.update_control_preview()
                    reason = row['drive_command'].get('reason', '')
                    if reason.startswith('competition_estimator'):
                        reasons.add(reason)
                    else:
                        ready |= elapsed < 2.4
                        recovered |= elapsed > 3.5
                    lost |= fused.worker.quality_snapshot().get('state') == 'bridging'
            self.assertTrue(ready, reasons)
            self.assertTrue(lost)
            self.assertTrue(recovered, reasons)
            self.assertIsNone(fused.worker.error)
            self.assertTrue(map_process.is_alive())
            self.assertTrue(any(row.get('blend_step_xy_m') for row in fused.worker.scans))
        finally:
            owner.close()
        self.assertFalse(map_process.is_alive())
        shadow = fused.report['control_odometry_shadow']
        self.assertFalse(shadow['authority'])
        self.assertIsNone(shadow['error'])
        self.assertEqual(shadow['evicted'], 0)
        self.assertIn('qualified', {row[3] for row in shadow['rows']})
        self.assertIn('OTOS unavailable', {row[3] for row in shadow['rows']})


if __name__ == '__main__':
    unittest.main()
