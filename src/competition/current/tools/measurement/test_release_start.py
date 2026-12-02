"""Exercise the packaged start input and the redundant sensor handoff offline."""

import json
from pathlib import Path
import subprocess
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / folder) for folder in ('src/prod', 'src/tests')]
from robot_core import dual_otos, otos_acquisition

if sys.platform == 'win32':
    # These cases call the packaged thread's I/O-free methods only.
    substitute = {name: ModuleType(name) for name in ('rclpy', 'rclpy.executors', 'rclpy.node', 'rclpy.qos',
                                                      'sensor_msgs', 'sensor_msgs.msg')}
    for module, names in {'rclpy.executors': ('SingleThreadedExecutor',), 'rclpy.node': ('Node',),
                           'rclpy.qos': ('HistoryPolicy', 'QoSProfile', 'ReliabilityPolicy'),
                           'sensor_msgs.msg': ('LaserScan',)}.items():
        for name in names:
            setattr(substitute[module], name, type(name, (), {}))
    with patch.dict(sys.modules, substitute):
        from perception_web_test import OTOSThread, PhysicalDeadmanThread
else:
    from perception_web_test import OTOSThread, PhysicalDeadmanThread


def sample(t, speed, *, x=None, gyro=True, translation=True):
    reading = otos_acquisition.Reading(t, t, (t * speed if x is None else x, 0., 0.), (speed, 0., 0.), None)
    return dual_otos.SensorSample(reading, gyro, translation)


class ReleaseStartTest(unittest.TestCase):
    def test_ready_requires_fresh_press_after_preheld_signal(self):
        physical = PhysicalDeadmanThread(SimpleNamespace(official_run=True, require_fresh_start=True), None)
        for active, ready in ((True, False), (True, True), (True, True), (False, True), (True, True)):
            self.assertFalse(physical._observe_start(active, ready))
        self.assertTrue(physical._observe_start(True, True))

    def test_readiness_loss_requires_another_release(self):
        physical = PhysicalDeadmanThread(SimpleNamespace(official_run=True, require_fresh_start=True), None)
        for active, ready in ((False, True), (True, True), (True, False), (True, True), (True, True)):
            self.assertFalse(physical._observe_start(active, ready))

    def test_fusion_uses_both_then_secondary_without_an_origin_jump(self):
        fusion = dual_otos.DualOtosFusion()
        p = [('primary', [sample(1.0, 0.1)]), ('secondary', [sample(1.0, 0.12, x=20.)])]
        fusion.update(1.0, p)
        both = [(name, [r[0], sample(1.01, speed, x=x)])
                for (name, r), speed, x in zip(p, (.1, .12), (.101, 20.0012), strict=True)]
        reading, status, source = fusion.update(1.01, both)
        self.assertEqual((status, source), (0, 'both'))
        self.assertAlmostEqual(reading.position[0], .0011)
        secondary = [*both[1][1], sample(1.02, .12, x=20.0024)]
        stale = [sample(.98, .1)]
        reading, status, source = fusion.update(1.022, [('primary', stale), ('secondary', secondary)])
        self.assertEqual((status, source), (0, 'secondary'))
        self.assertAlmostEqual(reading.position[0], .0023)
        self.assertIsNone(fusion.update(1.06, [('primary', stale), ('secondary', secondary)]))

    def test_translation_disagreement_withholds_displacement(self):
        fusion = dual_otos.DualOtosFusion()
        initialization = [(name, [sample(1., velocity)]) for name, velocity in (('primary', .1), ('secondary', .9))]
        fusion.update(1., initialization)
        next_samples = [(name, [*start, sample(1.01, start[0].reading.velocity[0])]) for name, start in initialization]
        reading, status, source = fusion.update(1.01, next_samples)
        self.assertEqual((reading.position[0], status, source), (0., dual_otos.OPTICAL_INVALID, 'heading only'))

    def test_active_reader_sends_qualified_sample_to_motion_ingress(self):
        args = SimpleNamespace(secondary_otos_bus=3)
        reader = OTOSThread(args, None)
        tape = sample(1., .15).reading
        with patch.object(dual_otos, 'run', side_effect=lambda a, stop, consume: consume(tape, 0, 'secondary')):
            with patch.object(reader, '_consume_sample') as motion_ingress:
                reader._run_dual()
        pose, before, _, status, status_t, source = motion_ingress.call_args.args
        self.assertEqual((pose.vx, before, status, status_t, source), (.15, 1., 0, 1., 'secondary'))

    def test_boot_profile_resolves_real_packaged_flags(self):
        command = [sys.executable, '-B', str(ROOT/'tools/measurement/run_combined_competition.py'), '--check',
                   '--secondary-otos-bus', '3', '--require-fresh-start', '--obstacle-fast-straights',
                   '--obstacle-volume-clearance', '--obstacle-rolling-preview']
        profile = json.loads(subprocess.check_output(command, cwd=ROOT, text=True))
        self.assertEqual(profile['secondary_otos_bus'], 3)
        self.assertEqual((profile['mode'], profile['direction']), ('auto', 'auto'))
        self.assertTrue(profile['physical_start'] and profile['fresh_press_required'])
        self.assertFalse(profile['hardware_accessed'] or profile['http_portal'])
        command[command.index('3')] = '1'
        invalid = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
        self.assertNotEqual(invalid.returncode, 0)
        self.assertIn('separate Linux I2C bus', invalid.stderr)


if __name__ == '__main__':
    unittest.main()
