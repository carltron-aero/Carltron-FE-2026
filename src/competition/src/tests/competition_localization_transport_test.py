"""Exercise the new process boundaries without sensors or actuators."""
import multiprocessing as mp
from pathlib import Path
import queue
import sys
import tempfile
import time
import unittest
from collections import deque

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "prod"))
from robot_core.localization_process import IndependentEstimator, PosteriorReader, SensorTransport
from robot_core.lidar_source_process import submit_native_scan
from robot_core.perception import Pose
from types import SimpleNamespace


class LocalizationTransportTest(unittest.TestCase):
    def test_lidar_age_coasts_at_200ms_stops_at_300ms_and_recovers(self):
        from robot_core.motion_process import measurement_imports
        measurement_imports()
        from curve_shadow import ShadowFusion
        for travel in (.001, .119, .201, .45):
            for age, mode in ((.199, ""), (.200, "slow"), (.299, "slow")):
                with self.subTest(travel=travel, age=age):
                    snapshot = dict(row=[0., 1., 1., 0., .8, 0., 0., 0.], last_source=0.,
                                    last_map=-age, xy_sigma_m=.01, otos_map_travel_m=travel,
                                    map_unapplied_m=0., translation_quality=dict(state="healthy", translation_used=True),
                                    map_support=[], motion_propagated=True)
                    pose = ShadowFusion.qualified_pose(snapshot, None, 0., False, True)
                    self.assertEqual(pose.otos_travel_mode, mode)
                    snapshot["last_map"] = -.300
                    with self.assertRaisesRegex(ValueError, "map support stale"):
                        ShadowFusion.qualified_pose(snapshot, None, 0., False, True)
                    snapshot["last_map"] = -.05
                    self.assertEqual(ShadowFusion.qualified_pose(snapshot,None,0.,False,True).otos_travel_mode, "")
                    snapshot["last_source"] = -.121
                    with self.assertRaisesRegex(ValueError, "state stale"):
                        ShadowFusion.qualified_pose(snapshot, None, 0., False, True)

    def test_native_scan_clock_and_reseed_boundary(self):
        bus = SensorTransport(mp.get_context("spawn"))
        self.addCleanup(bus.events.close)
        now = time.monotonic()
        bus.seed.value = now
        timings = dict(invalid_timestamp=0, midpoint_to_callback_ms=deque(), callback_to_submit_ms=deque())
        scan = SimpleNamespace(header_stamp_s=100., ros_now_s=100.08, ranges=[1.]*200,
                              angle_min=-3., angle_increment=.03, range_min=.06, range_max=8.,
                              time_increment=.0004)
        submit_native_scan(bus, scan, now-.01, timings)
        self.assertFalse(timings["midpoint_to_callback_ms"])
        submit_native_scan(bus, scan, now+.01, timings)
        kind, packet, _ = bus.events.get(timeout=1)
        self.assertEqual(kind, "scan")
        self.assertAlmostEqual(packet["stamp"], now+.01-.08)
        self.assertAlmostEqual(timings["midpoint_to_callback_ms"][0], 40.2)
        scan.header_stamp_s = 0.
        submit_native_scan(bus, scan, now+.01, timings)
        self.assertEqual(timings["invalid_timestamp"], 1)

    def test_full_inbox_carries_fault_to_next_admitted_sample(self):
        bus = SensorTransport(mp.get_context("spawn"))
        bus.events.close()
        bus.events = queue.Queue(1)
        bus.seed.value = 4.
        bus.otos(Pose(t=3.9))
        self.assertTrue(bus.events.empty())
        bus.otos(Pose(t=4.1))
        bus.otos(Pose(t=4.2, otos_status_raw=0x42))
        self.assertEqual(bus.otos_drops.value, 1)
        bus.events.get_nowait()
        bus.otos(Pose(t=4.3))
        self.assertEqual(bus.events.get_nowait()[1][7], 0x42)
        bus.otos(Pose(t=4.4))
        self.assertEqual(bus.events.get_nowait()[1][7], 0)

    def test_readers_are_independent_and_reseed_invalidates_both(self):
        bus = SensorTransport(mp.get_context("spawn"))
        self.addCleanup(bus.events.close)
        readers = [PosteriorReader(bus), PosteriorReader(bus)]
        fields = [SimpleNamespace(), SimpleNamespace()]
        bus.seed.value = 1.
        bus.posterior.put((1., {"last_source": 1.01}, None, None))
        for reader, field in zip(readers, fields):
            reader.refresh(field)
            self.assertEqual(field.snapshot["last_source"], 1.01)
        bus.seed.value = 2.
        for reader, field in zip(readers, fields):
            reader.refresh(field)
            self.assertIsNone(field.snapshot)
        bus.posterior.put((2., {"last_source": 2.01}, None, None))
        for reader, field in zip(readers, fields):
            reader.refresh(field)
            self.assertIsNone(field.error)
            self.assertEqual(field.snapshot["last_source"], 2.01)

    def test_service_consumes_only_new_epoch_after_reset(self):
        with tempfile.TemporaryDirectory() as folder:
            estimator = IndependentEstimator(Path(folder) / "estimator.json")
            estimator.boot()
            try:
                for epoch in range(2):
                    if epoch:
                        estimator.reset()
                    start = time.monotonic()
                    estimator.start(start, Pose(t=start))
                    for i in range(10):
                        time.sleep(.007)
                        estimator.bus.otos(Pose(t=time.monotonic(), x=i*.001, vx=.14))
                    deadline = time.monotonic()+2
                    while time.monotonic() < deadline and not estimator.quality_snapshot():
                        time.sleep(.01)
                    self.assertTrue(estimator.quality_snapshot())
                    self.assertGreater(estimator.field.snapshot["last_source"], start)
                    with self.assertRaisesRegex(ValueError, "map support stale"):
                        estimator.sample(time.monotonic())
            finally:
                report = estimator.close()
            self.assertIsNone(report["error"])
            self.assertEqual(report["direct_transport"]["consumed"]["otos"], 10, report["direct_transport"])


if __name__ == "__main__":
    unittest.main()
