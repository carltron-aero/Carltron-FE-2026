"""Check the onboard start gate and fallback to the foreground stop."""
import os
from types import SimpleNamespace
import unittest

import perception_web_test  # Adds the installed robot_core package to the import path.
from robot_core.clean_field import BayStartCheck
from robot_core.motion_process import MotionView


def pose(t, **changes):
    state = dict(t=t, x=.225, y=-1.385, h=0., vx=0., vy=0., vh=0.)
    state.update(changes)
    return SimpleNamespace(**state)


class CleanFieldTest(unittest.TestCase):
    def test_start_requires_continuous_qualified_rest_in_bay(self):
        check = BayStartCheck()
        self.assertFalse(check.observe(pose(1., x=.45), 1.))
        self.assertFalse(check.observe(pose(1.1), 1.1))
        self.assertFalse(check.observe(pose(1.1), 1.4))
        self.assertFalse(check.observe(pose(1.5, vx=.04), 1.5))
        self.assertFalse(check.observe(pose(2.), 2.))
        self.assertFalse(check.observe(None, 2.23))
        self.assertFalse(check.observe(pose(2.24), 2.24))
        self.assertFalse(check.observe(pose(2.50), 2.50))
        for t in (2.55, 2.60, 2.65, 2.70):
            self.assertFalse(check.observe(pose(t), t))
        self.assertTrue(check.observe(pose(2.76), 2.76))

    def test_closed_foreground_pipe_vetoes_motion_without_optical(self):
        reader, writer = os.pipe()
        view = MotionView.__new__(MotionView)
        view.replay_authority = view.direct_authority = view.optical = None
        view.terminal = reader
        try:
            os.set_blocking(reader, False)
            self.assertEqual(view.veto_reason(1.), '')
            os.close(writer)
            writer = None
            self.assertEqual(view.veto_reason(1.), 'foreground_supervisor_closed')
        finally:
            os.close(reader)
            if writer is not None:
                os.close(writer)
