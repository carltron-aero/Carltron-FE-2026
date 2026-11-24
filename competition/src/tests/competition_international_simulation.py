"""Offline cases for the International Final startup, signs and localization."""

import math
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'prod'))
from robot_core.international_rules import StartButton, sign_height_class, sign_passing_color
from robot_core.international_start import classify_start
from robot_core.competition_parking import Bay, Position, _rect_gap
from robot_core.navigation_global import (_bottom_first_gate_status, _build_global_waypoints, _project_to_direction,
                                          _sample_fixed_waypoint_route, _start_section_obstacle_slot_allowed)
from robot_core.perception import (LidarScanInput, Pose, RobotPerception, arbitrate_obstacle_section_candidates, estimate_runtime_lidar_pose, obstacle_slots, parse_args,
                                   obstacle_slot_allowed_by_start_section_rule, parking_x_bounds)

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools' / 'measurement'))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools' / 'localization'))
from curve_shadow import ShadowFusion


class OTOSTravelQualification(unittest.TestCase):
    def test_delayed_map_distance_gates_and_recovery(self):
        fusion = ShadowFusion(SimpleNamespace(t=1.), [1., 1., 0.])
        fusion.snapshot = dict(row=[1.20, 1., 1., 0., .60, 0., 0., 1.20], last_source=1.20,
                               last_map=1., xy_sigma_m=.101, otos_map_travel_m=.105,
                               map_unapplied_m=.01, translation_quality=dict(translation_used=True), map_support=[])
        with self.assertRaisesRegex(ValueError, 'covariance'):
            fusion.control_sample(1.21)
        self.assertEqual(fusion.control_sample(1.21, allow_otos_travel=True).otos_travel_mode, 'relative')
        fusion.snapshot['otos_map_travel_m'] = .123
        self.assertEqual(fusion.control_sample(1.21, allow_otos_travel=True).otos_travel_mode, 'slow')
        fusion.snapshot['otos_map_travel_m'] = .201
        with self.assertRaisesRegex(ValueError, 'travel exhausted'):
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
