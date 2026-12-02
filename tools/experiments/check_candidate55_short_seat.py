"""Exercise the archived Candidate 55 short-sign decision with controlled input evidence."""

from types import SimpleNamespace
import unittest
from unittest.mock import patch

from short_seat_resolution import ShortSeatResolution


NEAR = 'bottom_40_0'
OTHER = 'bottom_60_0'
TARGETS = ((.40, 0.), (.60, 0.))


class ShortSeatCases(unittest.TestCase):
    def setUp(self):
        self.resolver = ShortSeatResolution((NEAR, OTHER), TARGETS)
        self.published = []
        self.run = SimpleNamespace(navigation_signs=SimpleNamespace(
            signs={NEAR: ['green', 50], OTHER: ['green', 50]}, pending_lidar={}, short_seat_choices={}),
            packet_started=None, start=0., publish=lambda *args: self.published.append(args))
        self.pose = ((0., 0.), 0.)

    def rgb(self, stamp):
        cases = tuple(self.resolver.candidates(self.run.navigation_signs))
        with patch('short_seat_resolution.centred_colour', side_effect=[(.99, True), (.25, False)]):
            self.resolver.observe(self.run, cases, 'rgb', self.pose, 0, None, stamp)

    def depth(self, stamp, agrees=True):
        cases = tuple(self.resolver.candidates(self.run.navigation_signs))
        votes = [(8, 0), (0, 10)]
        with patch('short_seat_resolution.seat_depth_evidence', side_effect=votes if agrees else votes[::-1]):
            self.resolver.observe(self.run, cases, 'depth-left', self.pose, 0, object(), stamp)

    def test_selects_one_seat_after_three_colour_and_two_depth_observations(self):
        for stamp in (1., 1.06, 1.12):
            self.rgb(stamp)
        self.depth(1.13)
        self.assertEqual(self.published, [])
        self.depth(1.18)
        self.assertEqual(len(self.published), 1)
        target, event, _, _ = self.published[0]
        self.assertEqual(target, NEAR)
        self.assertEqual(event['short_seat_choice'], [OTHER, 'green'])
        self.assertEqual((event['rgb_frames'], event['depth_frames']), (3, 2))

    def test_conflicting_or_expired_evidence_leaves_the_conflict_unresolved(self):
        for stamp in (1., 1.06, 1.12):
            self.rgb(stamp)
        for stamp in (1.13, 1.18):
            self.depth(stamp, agrees=False)
        for stamp in (1.50, 1.55):
            self.depth(stamp)
        self.assertEqual(self.published, [])


if __name__ == '__main__':
    unittest.main(verbosity=2)
