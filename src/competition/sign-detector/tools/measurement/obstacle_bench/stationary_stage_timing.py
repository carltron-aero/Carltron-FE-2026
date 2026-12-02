"""Exclusive CPU accounting for the isolated perception comparisons."""

from collections import defaultdict
from contextlib import contextmanager
from functools import wraps
import time


class StageTiming:
    def __init__(self):
        self.rows = defaultdict(lambda: [0, 0, 0])
        self.stack = []

    def wrap(self, owner, attribute, label):
        base = getattr(owner, attribute)

        @wraps(base)
        def measured(*args, **kwargs):
            started = time.thread_time_ns()
            self.stack.append(0)
            try:
                return base(*args, **kwargs)
            finally:
                total = time.thread_time_ns()-started
                children = self.stack.pop()
                if self.stack:
                    self.stack[-1] += total
                row = self.rows[label]
                row[0] += 1
                row[1] += total-children
                row[2] += total

        setattr(owner, attribute, measured)

    @contextmanager
    def scope(self, label):
        started = time.thread_time_ns()
        self.stack.append(0)
        try:
            yield
        finally:
            total = time.thread_time_ns()-started
            children = self.stack.pop()
            if self.stack:
                self.stack[-1] += total
            row = self.rows[label]
            row[0] += 1
            row[1] += total-children
            row[2] += total

    def snapshot(self):
        return {label: list(counts) for label, counts in self.rows.items()}


def perception_timing(live):
    import benchmark_arrival_slots as bench
    import benchmark_blind_slots as features
    import depth_contrast_shape as width
    import replay_perception_policy as policy
    import serve_full_perception as replay
    from sparse_camera_colour import NativeRGBGrid

    timing = StageTiming()
    for owner, name, label in (
        (live.PoseFeed, 'refresh', 'pose trace ingestion'), (live.CausalPose, 'at', 'pose lookup'),
        (live.Mailbox, 'take', 'input mailbox read'), (live.LiveRun, 'install', 'input decoding and handoff'),
        (live.LiveRun, 'depth_codes', 'depth packet checks'),
        (live, 'registered_rays', 'accepted LiDAR registration'), (bench, 'june_hits', 'LiDAR slot hits'),
        (bench, 'lidar_evidence', 'LiDAR clearance'), (bench, 'vote_at', 'voting'),
        (bench, 'clear_slots', 'batched LiDAR clearance'),
        (bench, 'sweep_evidence', 'native LiDAR slot evidence'), (width, 'native_face', 'native depth components'),
        (live.LiveRun, 'relative_presence', 'pose-gap detection'), (live, 'floor_contrast', 'pose-gap RGB'),
        (live, 'convert_rgb', 'full-frame RGB conversion'),
        (policy, 'sample_colour_patch', 'RGB patch projection'),
        (policy, 'classify_colour_patch', 'RGB patch classification'),
        (features.Features, 'rgb', 'detailed RGB'), (features, 'rgb_face', 'RGB face classification'),
        (replay, 'floor_contrast', 'RGB floor contrast'), (NativeRGBGrid, 'sample', 'cropped RGB sampling'),
        (policy.ReplayPolicy, 'rgb', 'RGB decision and cadence'), (policy.ReplayPolicy, 'floor', 'depth floor selection'),
        (policy.ReplayPolicy, 'early_colour', 'provisional RGB decisions'),
        (live, 'dynamic_floor', 'depth floor fit'), (policy.ReplayPolicy, 'prepare_depth', 'depth frame maps'),
        (policy.DepthFrame, 'masks', 'depth slot radius masks'), (policy.DepthFrame, 'lower_face', 'depth frame components'),
        (bench, 'depth_observation', 'depth slot orchestration'), (bench, 'depth_contrast_shape', 'depth height evidence'),
        (width, 'lower_face', 'depth slot component search'), (width, 'follow_face_width', 'depth width sweep'),
        (width, 'side_separation', 'depth upper edge separation'), (live.LiveRun, 'publish', 'decision log'),
    ):
        timing.wrap(owner, name, label)
    return timing
