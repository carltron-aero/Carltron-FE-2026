import math
from pathlib import Path
import tempfile
import unittest

from plan_open_campaign import (
    LANDING_SPEED, RETURN_MARGIN, ROOT, SECTIONS, cases_for_shape, island, landing_cap, physical_shapes,
    run_block, staging_target, trial_brake_confirmed, turnaround,
)


class SimulatedOwner:
    def __init__(self):
        self.pose = staging_target()['rear_axle_pose_m_rad']
        self.direction = 'CLOCK'
        self.interrupt = False
        self.stale = False
        self.verified = True
        self.starts = self.moves = self.brakes = 0

    def layout_confirmed(self, bounds):
        return bounds == (1., 2., 1., 2.)

    def stationary_pose(self):
        now = 20.
        return now, [dict(t=now-.04*i-(.20 if self.stale else 0.), pose=self.pose,
                          map_age_s=.07, speed_mps=0., yaw_rate_rad_s=0.) for i in range(4, -1, -1)], self.direction

    def run_legs(self, legs):
        assert all(leg.minimum_gap_m >= RETURN_MARGIN for leg in legs)
        self.moves += 1
        if self.interrupt:
            self.interrupt = False
            return 'recoverable_stop'
        self.pose = legs[-1].points[-1]
        return 'settled'

    def arm_recording(self, shape, case, speed):
        return f'{shape}-{case}-{speed:.2f}'

    def run_open(self, speed, capture):
        self.starts += 1
        return dict(finished=True, capture_verified=self.verified, receipt=capture,
                    laps=3, mode='free', direction=self.direction)

    def brake(self):
        self.brakes += 1


class OpenCampaignTests(unittest.TestCase):
    def test_six_builds_cover_all_relative_rotations_and_repeat_each_core_pose(self):
        shapes = physical_shapes()
        self.assertEqual(len(shapes), 6)
        core, full, relative = [], [], set()
        for shape in shapes:
            first = cases_for_shape(shape, 41, 'core')
            both = cases_for_shape(shape, 41, 'full')
            for case in first:
                self.assertIn(case, both)
            for case in both:
                relative.add(tuple(case['relative_widths_m']))
                owner = SimulatedOwner()
                owner.pose = case['rear_axle_pose_m_rad']
                now, samples, _ = owner.stationary_pose()
                self.assertTrue(trial_brake_confirmed(samples, case, shape, now), case)
            core.extend(first)
            full.extend(both)
        self.assertEqual((len(core), len(full), len(relative)), (64, 128, 16))

    def test_turnaround_in_narrowest_shape_and_slow_landing_envelope(self):
        for direction in ('CLOCK', 'COUNTER'):
            start = staging_target(direction)['rear_axle_pose_m_rad']
            legs = turnaround(start, direction, island((.60,)*4))
            self.assertEqual([leg.travel for leg in legs], [1, -1, 1])
            end = legs[-1].points[-1]
            self.assertLess(math.dist(start[:2], end[:2]), 1.e-9)
            self.assertAlmostEqual(abs(math.remainder(end[2]-start[2], math.tau)), math.pi)
        self.assertEqual(landing_cap(.80, .60), .60)
        self.assertAlmostEqual(landing_cap(.20, .60), LANDING_SPEED)
        self.assertLess(landing_cap(.40, .60), .60)

    def test_recoverable_stop_replans_and_verified_trials_survive_resume(self):
        owner = SimulatedOwner()
        owner.interrupt = True
        group = self.group()
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            journal = Path(folder)/'outcomes.jsonl'
            self.assertTrue(run_block(group, journal, owner, 1.20))
            self.assertGreaterEqual(owner.moves, 3)
            self.assertEqual(owner.starts, 1)
            self.assertTrue(run_block(group, journal, owner, 1.20))
            self.assertEqual(owner.starts, 1)
            self.assertEqual(len(journal.read_text().splitlines()), 1)

    def test_stale_pose_and_incomplete_acquisition_hold_campaign(self):
        owner = SimulatedOwner()
        owner.stale = True
        group = self.group()
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            journal = Path(folder)/'outcomes.jsonl'
            self.assertFalse(run_block(group, journal, owner, 1.20))
            self.assertEqual(owner.starts, 0)
            self.assertEqual(owner.moves, 0)
            owner.stale = False
            owner.verified = False
            self.assertFalse(run_block(group, journal, owner, 1.20))
            owner.verified = True
            self.assertTrue(run_block(group, journal, owner, 1.20))
            self.assertEqual(owner.starts, 2)

    @staticmethod
    def group():
        widths = (1.,)*4
        cases = cases_for_shape(widths, 41, 'core')
        return dict(id='square', widths_m=dict(zip(SECTIONS, widths)), island_field_m=island(widths), cases=cases[:1])


if __name__ == '__main__':
    unittest.main()
