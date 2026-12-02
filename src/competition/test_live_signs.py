import sys
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'src/prod'))

from robot_core.live_signs import LiveSignRuntime, load_calibration, project_signs


class LiveSignTests(unittest.TestCase):
    def setUp(self):
        self.inner = {'id': 'right_60_50', 'section': 'right', 'x': .9, 'y': 0., 'row_m': .60}
        self.outer = {'id': 'right_40_50', 'section': 'right', 'x': 1.1, 'y': 0., 'row_m': .40}
        self.slots = {slot['id']: slot for slot in (self.inner, self.outer)}

    def test_joint_confirmation_reaches_passing_colour(self):
        found = dict(self.inner, known=True, color='RED', color_measurements=[{'label': 'RED'}])
        for height, expected in ((50, 'GREEN'), (100, 'RED'), (150, 'GREEN')):
            result, = project_signs([found], self.slots, {self.inner['id']: ['red', height]})
            self.assertEqual((result['sign_height_mm'], result['known_color']), (height, expected))
            self.assertFalse(result['height_pending'])
        pending, = project_signs([found], self.slots, {})
        self.assertTrue(pending['height_pending'])
        self.assertEqual(pending['color_measurements'], [])

    def test_conflicting_rows_remain_pending(self):
        signs = {self.inner['id']: ['red', 100], self.outer['id']: ['green', 50]}
        results = project_signs([], self.slots, signs)
        self.assertEqual(len(results), 2)
        self.assertTrue(all(item['height_pending'] for item in results))

    def test_stale_input_can_recover_and_new_pose_epoch_rejects_previous_map(self):
        runtime = LiveSignRuntime({}, {})
        runtime.estimator = SimpleNamespace(bus=SimpleNamespace(seed=SimpleNamespace(value=10.)))
        runtime.worker = SimpleNamespace(poll=lambda: None)
        runtime.slots = self.slots
        packet = dict(generation=10., created=11., signs={self.inner['id']: ['green', 50]},
                      frame_times=dict(accepted_lidar=11., rgb=11., left=11., right=10.5))
        runtime.sign_mailbox = SimpleNamespace(take=lambda *args, **kwargs: (1, packet, b''))
        with patch('robot_core.live_signs.time.monotonic', return_value=11.1):
            self.assertFalse(runtime.sample([])[1])
            packet['frame_times']['right'] = 11.
            signs, healthy = runtime.sample([])
            self.assertTrue(healthy)
            self.assertEqual(signs[0]['known_color'], 'RED')
            runtime.estimator.bus.seed.value = 11.
            self.assertEqual(runtime.sample([]), ([], False))

    def test_calibration_ships_with_the_package(self):
        calibration = load_calibration((ROOT / 'sign-detector/calibration.json').read_bytes())
        self.assertEqual(set(calibration['floors']), {'left', 'right'})


if __name__ == '__main__':
    unittest.main()
