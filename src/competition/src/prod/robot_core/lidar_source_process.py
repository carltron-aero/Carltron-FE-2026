"""A dedicated ROS receiver for timestamped scans used by localization."""

from collections import deque
import gc
import json
import math
import multiprocessing as mp
import os
import time


def submit_native_scan(bus, scan, received, report):
    """Translate ROS beam time to monotonic time at the receiver boundary."""
    interval = scan.time_increment
    age = scan.ros_now_s - scan.header_stamp_s
    if (not 1 < scan.header_stamp_s or not math.isfinite(age) or not -.02 <= age <= .35
            or not 0 < interval < .002 or not len(scan.ranges)):
        report["invalid_timestamp"] += 1
        return
    midpoint_age = age - (len(scan.ranges) - 1) * interval * .5
    if midpoint_age < -.002:
        report["invalid_timestamp"] += 1
        return
    if received > bus.seed.value:
        bus.scan(scan, received - age, received, interval)
        report["midpoint_to_callback_ms"].append(midpoint_age * 1000)
        report["callback_to_submit_ms"].append((time.monotonic() - received) * 1000)


def receive_ros_scans(bus, topic, stop, ready, report_file):
    import numpy as np
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan
    from types import SimpleNamespace

    context = Context()
    rclpy.init(context=context)
    node = Node("competition_localization_scan_source", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    report = dict(received=0, invalid_timestamp=0, midpoint_to_callback_ms=deque(maxlen=30000),
                  callback_to_submit_ms=deque(maxlen=30000), scan_arrival_gap_ms=deque(maxlen=30000),
                  first_beam_to_dds_publish_ms=deque(maxlen=30000),
                  dds_publish_to_callback_ms=deque(maxlen=30000),
                  dds_publish_to_receive_ms=deque(maxlen=30000),
                  dds_receive_to_callback_ms=deque(maxlen=30000))
    previous = None

    def on_scan(msg, info):
        nonlocal previous
        received = time.monotonic()
        now = node.get_clock().now().nanoseconds
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        report["received"] += 1
        if previous is not None:
            report["scan_arrival_gap_ms"].append((received - previous) * 1000)
        previous = received
        published_ns = info.get("source_timestamp", 0)
        delivered_ns = info.get("received_timestamp", 0)
        # Some middleware omits a timestamp or uses a clock unrelated to ROS.
        # Only combine stamps that agree with the local epoch.
        if stamp > 0 and stamp <= published_ns <= now and now - stamp <= 1_000_000_000:
            report["first_beam_to_dds_publish_ms"].append((published_ns - stamp) * 1e-6)
            report["dds_publish_to_callback_ms"].append((now - published_ns) * 1e-6)
            if published_ns <= delivered_ns <= now:
                report["dds_publish_to_receive_ms"].append((delivered_ns - published_ns) * 1e-6)
                report["dds_receive_to_callback_ms"].append((now - delivered_ns) * 1e-6)
        scan = SimpleNamespace(header_stamp_s=stamp * 1e-9, ros_now_s=now * 1e-9,
                               time_increment=msg.time_increment, angle_min=msg.angle_min,
                               angle_increment=msg.angle_increment, range_min=msg.range_min,
                               range_max=msg.range_max, ranges=msg.ranges)
        submit_native_scan(bus, scan, received, report)

    node.create_subscription(LaserScan, topic, on_scan, QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    gc.collect()
    gc.freeze()
    ready.set()
    try:
        parent = mp.parent_process()
        while not stop.is_set() and parent.is_alive():
            executor.spin_once(timeout_sec=.025)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
        for key, values in report.items():
            if isinstance(values, deque):
                report[key] = dict(zip(("p50", "p95", "p99", "max"),
                                       np.percentile(values, (50, 95, 99, 100)).tolist())) if values else {}
        report_file.write_text(json.dumps(report), encoding="utf-8")
        bus.events.close()
        bus.events.join_thread()


class DirectLidarSource:
    def __init__(self, estimator, topic, report_file):
        from process_parent_lifetime import owned_child
        self.stop_event = estimator.ctx.Event()
        self.ready = estimator.ctx.Event()
        self.process = estimator.ctx.Process(target=owned_child, args=(
            os.getpid(), receive_ros_scans, estimator.bus, topic, self.stop_event, self.ready, report_file),
            name="competition-lidar-receiver")

    def start(self):
        self.process.start()
        if not self.ready.wait(8) or not self.process.is_alive():
            self.stop()
            raise RuntimeError("The direct competition LiDAR receiver failed to start")

    def stop(self):
        self.stop_event.set()
        self.process.join(3)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(2)
            raise RuntimeError("The direct competition LiDAR receiver did not drain")
