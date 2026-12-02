"""Replay and score obstacle votes updated at native sensor receipt times."""

import argparse
from bisect import insort
from collections import Counter, deque
from dataclasses import dataclass, field
from heapq import merge
import json
import math
from pathlib import Path
import time

import numpy as np

from benchmark_blind_slots import Features, KEYS, accepted_floor_height, score, write
from benchmark_sign_deadline import camera_origins
from body_frame_presence import unregistered_presence
from depth_area_shape import depth_area_shape
from depth_contrast_shape import depth_contrast_shape
from export_perception_inspector import depth_neighbourhood
from replay_approach_evidence import ANALYSIS, CALIBRATION, DEADLINES, Recording, cv2
from replay_perception_policy import MODES, ReplayPolicy, classify_colour_patch, sample_colour_patch
from score_approach_evidence import outcomes
from score_survey_frames import clock_offset, depth_projection, lidar_evidence, pose_at, read_pose, rotation
from slot_evidence import CLASSES
from native_slot_kernels import sweep_evidence
from survey_perception_models import U
from sweep_slot_geometry import clear_slots
from survey_floor_contrast import floor_contrast
from depth_seat_clearance import seat_depth_evidence, seat_floor_mask, seat_volume_mask
from short_seat_background import seat_background_vote


VOTE_WINDOW_S = .65
BAY_COLOUR_HEIGHTS = np.linspace(.064, .084, 7)


def bay_sign_colour(run, pose, index, goal):
    """Vote on the colour of the body while the initial gate is close."""
    sampler = run.rgb_grid(index).sample
    floor = floor_contrast(None, run.lens, pose, goal, run.field_size, run.island, sampler=sampler,
                           local_white=run.rgb_alignment is not None, colour_only=True, maximum_range_m=.60)
    floor_colour = floor.get('colour') if abs(floor.get('offset_mm', 1000)) <= 25 else None
    patch = sample_colour_patch(run, pose, index, goal, native=True, sweep=True, fast=True,
                                heights=BAY_COLOUR_HEIGHTS, minimum_range_m=.18)
    face_colour = classify_colour_patch(*patch, sweep=True) if patch is not None else None
    return None if floor_colour and face_colour and floor_colour != face_colour else floor_colour or face_colour


def june_hits(points, centres, origin):
    """June's range-dependent ROI and compactness test on one deskewed sweep."""
    delta = points[:, None, :]-centres[None, :, :]
    masks = np.einsum("nsi,nsi->ns", delta, delta) <= .09**2
    distances = np.linalg.norm(centres-origin, axis=1)
    required = np.maximum(4, np.floor(.405*8.965440218414198*np.maximum(distances, 1e-6)**(-.9158148274300266)))
    result = {}
    for slot_index in np.flatnonzero(masks.sum(axis=0) >= required):
        chosen = points[masks[:, slot_index]]
        centre = chosen.mean(axis=0)
        rms = np.sqrt(np.mean(np.sum((chosen-centre)**2, axis=1)))
        if len(chosen) >= 10 or rms <= .045:
            result[int(slot_index)] = centre
    return result


def timed_stream(times, indices, source):
    for stamp, index in zip(times, indices):
        yield stamp, source, index


def arrivals(run):
    streams = [timed_stream(*run.available["rgb"], "rgb"), timed_stream(*run.available["lidar"], "lidar")]
    streams.extend(timed_stream(times, range(len(times)), side) for side, (times, _, _) in run.depth.items())
    return merge(*streams)


@dataclass
class SlotTrack:
    goal: np.ndarray
    lidar: deque = field(default_factory=lambda: deque(maxlen=5))
    clear: deque = field(default_factory=deque)
    ranges: deque = field(default_factory=deque)
    colour_votes: deque = field(default_factory=deque)
    early_colour_votes: deque = field(default_factory=deque)
    rgb_height: deque = field(default_factory=deque)
    depth_height: deque = field(default_factory=deque)
    weak_standard: deque = field(default_factory=deque)
    standard_edges: deque | None = None
    associated_clearance: tuple | None = None
    last_depth_pose_recheck: float = -math.inf
    short_pose_faces: tuple | None = None
    short_pose_match: tuple | None = None
    lidar_seen: bool = False
    lidar_ever_confirmed: bool = False
    position: list | None = None
    exact_site: bool = False
    approached: bool = False
    colour: str | None = None
    height: int | None = None
    last_rgb_sample: float = -float("inf")
    last_rgb_full: float = -float("inf")
    last_depth_fits: dict = field(default_factory=dict)
    last_lidar_centroid: tuple = ((), None)
    last_ranges: tuple = (None, None, 0)
    last_height_vote: tuple = (None, (None, 0))
    short_history_checked: bool = False
    depth_prompt_checked: bool = False
    previous_depth_prompt: tuple | None = None
    depth_prompt_s: float = -float("inf")
    far_background_face: tuple | None = None
    far_background_prompt_s: float = -float("inf")
    short_background_faces: dict = field(default_factory=dict)
    short_colour_cues: dict | None = None
    registered_short_faces: dict | None = None

    def trim(self, now):
        for history in (self.clear, self.ranges, self.colour_votes, self.early_colour_votes, self.rgb_height,
                        self.depth_height):
            while history and history[0][0] < now-VOTE_WINDOW_S:
                history.popleft()
        while self.lidar and self.lidar[0][0] < now-VOTE_WINDOW_S:
            self.lidar.popleft()
        while self.weak_standard and self.weak_standard[0] < now-.25:
            self.weak_standard.popleft()
        while self.standard_edges and self.standard_edges[0][0] < now-.30:
            self.standard_edges.popleft()

    def lidar_hits(self):
        return [(stamp, point) for stamp, point in self.lidar if point is not None]


def majority(history, minimum):
    counts = Counter(label for _, label in history)
    if not counts:
        return None
    label, count = counts.most_common(1)[0]
    if count >= minimum and count*3 >= 2*len(history):
        return label
    return None


def height_vote(track, *, require_depth_after_lidar=False, consensus_depth=False, deadline_evidence=False,
                lidar_association=False, range_height_consensus=False, corroborated_depth_timing=False):
    """One vote per native packet. A change requires a new multi-packet majority."""
    depths = [(stamp, label) for stamp, label, _ in track.depth_height]
    votes = sorted(depths+list(track.rgb_height))
    labels = (50,) if not track.lidar_seen else (100, 150)
    eligible_votes = [(stamp, label) for stamp, label in votes if label in labels]
    ranked = Counter(label for _, label in eligible_votes)
    qualified = []
    for label in labels:
        depth_count = sum(choice == label for _, choice in depths)
        rgb_count = sum(choice == label for _, choice in track.rgb_height)
        strong = sum(choice == label and confident for _, choice, confident in track.depth_height)
        support = [stamp for stamp, choice in eligible_votes if choice == label]
        if not support or support[-1]-support[0] < .060:
            continue
        agreeing = depth_count >= 2 and rgb_count >= 2
        if label == 50:
            repeated_clear = len(track.clear) >= 3 and len(track.lidar_hits()) < 2
            rgb_only = rgb_count >= 4 and not (require_depth_after_lidar and track.lidar_ever_confirmed)
            power = repeated_clear and (depth_count >= 3 or agreeing or rgb_only)
        else:
            power = agreeing or strong >= 3
            if consensus_depth and track.height is None and depth_count >= 6:
                # Several individually resolved depth packets can support an
                # initial height without a strong single-packet clearance fit.
                measured = [stamp for stamp, choice in depths if choice == label]
                power |= (measured[-1]-measured[0] >= .20 and depth_count == len(depths)
                          and not any(choice != label for _, choice in track.rgb_height))
        if power and (ranked[label]*3 >= 2*len(eligible_votes) or strong >= 4 and strong >= ranked.total()-ranked[label]+2):
            # Keep the current class through a sparse or split window.
            if track.height in (None, label) or ranked[label] >= 4 and (depth_count >= 3 or agreeing):
                qualified.append((label, len(support)))
    if len(qualified) == 1:
        return qualified[0]
    if not qualified and deadline_evidence and (supported := corroborated_initial_height(
            track, depths, lidar_association=lidar_association)):
        return supported
    if (not qualified and track.lidar_seen and track.height is None and len(track.weak_standard) >= 2
            and all(choice == 100 for _, choice in depths) and not any(choice == 150 for _, choice in track.rgb_height)):
        strong_standard = [stamp for stamp, choice, quality in track.depth_height
                           if choice == 100 and quality and abs(stamp-track.weak_standard[-1]) <= .25]
        if (strong_standard and max(strong_standard[-1], track.weak_standard[-1]) -
                min(strong_standard[0], track.weak_standard[0]) >= .075):
            return 100, len(strong_standard)+len(track.weak_standard)
    if not qualified and (edge_vote := repeated_standard_height(track, depths)):
        return edge_vote
    if range_height_consensus and (supported := associated_range_height(track)):
        return supported
    if corroborated_depth_timing:
        if range_height_consensus and (supported := stable_standard_height_pair(track)):
            return supported
        return separated_range_height(track)
    return None, 0


def associated_range_height(track):
    if track.height is not None or not track.exact_site or not track.lidar_seen or track.position is None:
        return None
    depths = track.depth_height
    if len(depths) >= 2:
        first, second = depths[-2], depths[-1]
        earlier_s, label, earlier_strong = first
        latest_s, latest_label, latest_strong = second
        if (label in (100, 150) and label == latest_label and earlier_strong and latest_strong
                and .043 <= latest_s-earlier_s <= .105
                and all(choice == label for _, choice, _ in depths)
                and all(choice == label for _, choice in track.rgb_height)):
            faces = {stamp: (point, exact) for stamp, point, exact in track.ranges
                     if stamp in (earlier_s, latest_s)}
            if len(faces) == 2 and faces[latest_s][1]:
                earlier, latest = faces[earlier_s][0], faces[latest_s][0]
                hits = [(stamp, point) for stamp, point in track.lidar_hits() if abs(latest_s-stamp) <= .20]
                if (math.dist(earlier, track.goal) <= .110 and math.dist(latest, track.goal) <= .065
                        and math.dist(earlier, latest) <= .100 and len(hits) >= 3
                        and hits[-1][0]-hits[0][0] >= .085
                        and all(math.dist(point, latest) <= .075 and math.dist(point, earlier) <= .105
                                for _, point in hits)):
                    return label, 2
    if not (track.colour and track.associated_clearance and track.weak_standard):
        return None
    stamp, point = track.associated_clearance
    heights = track.rgb_height
    if (track.weak_standard[-1] != stamp or len(heights) < 3
            or any(label != 100 for _, label in heights) or heights[-1][0]-heights[0][0] < .125
            or abs(heights[-1][0]-stamp) > .11 or any(label != 100 for _, label, _ in depths)):
        return None
    hits = [(received, xy) for received, xy in track.lidar_hits() if abs(received-stamp) <= .30]
    if (len(hits) >= 3 and abs(hits[-1][0]-stamp) <= .12 and hits[-1][0]-hits[0][0] >= .10
            and all(math.dist(xy, track.goal) <= .078 for _, xy in hits)
            and math.dist(track.position, point) <= .190):
        return 100, len(heights)+1
    return None


def stable_standard_height_pair(track):
    """Use a stable LiDAR centroid to associate a consistent short span of depth readings."""
    if (track.height is not None or not (track.colour and track.exact_site and track.lidar_seen)
            or track.position is None or len(track.depth_height) < 2):
        return None
    earlier, _, first_strong = track.depth_height[-2]
    latest, _, last_strong = track.depth_height[-1]
    if (not (first_strong and last_strong and .043 <= latest-earlier <= .100)
            or any(label != 100 for _, label, _ in track.depth_height)
            or any(label != 100 for _, label in track.rgb_height)):
        return None
    faces = {stamp: point for stamp, point, _ in track.ranges if stamp in (earlier, latest)}
    if len(faces) != 2:
        return None
    first, last = faces[earlier], faces[latest]
    if (math.dist(first, last) > .035 or max(math.dist(track.goal, first), math.dist(track.goal, last)) > .115
            or max(math.dist(track.position, first), math.dist(track.position, last)) > .090):
        return None
    hits = [(stamp, point) for stamp, point in track.lidar_hits() if 0 <= latest-stamp <= .30]
    if (len(hits) >= 4 and latest-hits[-1][0] <= .08 and hits[-1][0]-hits[0][0] >= .145
            and all(math.dist(point, track.position) <= .024 for _, point in hits)):
        return 100, 2
    return None


def separated_range_height(track):
    """A more widely spaced height pair needs stronger scan-plane support."""
    if (track.height is not None or not (track.colour and track.exact_site and track.lidar_seen)
            or track.position is None or len(track.depth_height) < 2):
        return None, 0
    first, latest = track.depth_height[-2], track.depth_height[-1]
    earlier, label, first_strong = first
    now, latest_label, latest_strong = latest
    if (not first_strong or not latest_strong or label not in (100, 150) or label != latest_label
            or not .105 < now-earlier <= .180 or any(value != label for _, value, _ in track.depth_height)
            or any(value != label for _, value in track.rgb_height)):
        return None, 0
    faces = {stamp: (point, exact) for stamp, point, exact in track.ranges if stamp in (earlier, now)}
    if len(faces) != 2 or not faces[now][1]:
        return None, 0
    first_point, last_point = faces[earlier][0], faces[now][0]
    if (math.dist(first_point, last_point) > .050 or math.dist(first_point, track.goal) > .125
            or math.dist(last_point, track.goal) > .095):
        return None, 0
    hits = [(stamp, point) for stamp, point in track.lidar_hits() if abs(now-stamp) <= .24]
    if (len(hits) < 4 or now-hits[-1][0] > .08 or hits[-1][0]-hits[0][0] < .13
            or any(math.dist(point, track.goal) > .078 or math.dist(point, last_point) > .100
                   or math.dist(point, first_point) > .120 for _, point in hits)):
        return None, 0
    return label, 2


def repeated_standard_height(track, depths):
    if (not track.lidar_seen or track.height is not None or not track.standard_edges
            or len(track.standard_edges) < 2 or any(label != 100 for _, label in depths)):
        return None
    now, latest, latest_strong, latest_top, latest_side = track.standard_edges[-1]
    then, earlier, earlier_strong, earlier_top, earlier_side = track.standard_edges[-2]
    if (not (latest_strong or earlier_strong) or latest_side != earlier_side
            or not .038 <= now-then <= .125 or math.dist(latest, earlier) > .065
            or abs(latest_top-earlier_top) > .012):
        return None
    rgb = [label for stamp, label in track.rgb_height if abs(now-stamp) <= .30]
    if rgb and all(label == 100 for label in rgb):
        return 100, len(rgb)+2
    return None


def corroborated_initial_height(track, depths, *, lidar_association=False):
    """Allow one strong depth measurement when two independent RGB frames agree."""
    if (track.height is not None or not track.lidar_seen or track.position is None
            or not track.depth_height or len(track.rgb_height) < 2):
        return None
    stamp, label, strong = track.depth_height[-1]
    if (label not in (100, 150) or not strong or any(choice != label for _, choice in depths)
            or any(choice != label for _, choice in track.rgb_height)):
        return None
    position = next((point for receipt, point, _ in track.ranges if receipt == stamp), None)
    if position is None:
        return None
    drift = math.dist(position, track.position)
    rgb = [receipt for receipt, _ in track.rgb_height if abs(receipt-stamp) <= .26]
    if drift <= .135 and len(rgb) >= 2 and rgb[-1]-rgb[0] >= .060:
        return label, len(rgb)+1
    if not lidar_association or drift > .205 or math.dist(position,track.goal) > .185:
        return None
    hits = track.lidar_hits()
    if len(hits) < 3 or not any(abs(stamp-receipt) <= .18 for receipt,_ in hits):
        return None
    rgb = [receipt for receipt,_ in track.rgb_height if abs(receipt-stamp) <= .38]
    if len(rgb) >= 2 and rgb[-1]-rgb[0] >= .060:
        return label, len(rgb)+1
    return None


def corroborated_short_colour(track, now):
    """Use a provisional colour only after a later RGB frame confirms both attributes."""
    if len(track.lidar_hits()) >= 2 or math.dist(track.position, track.goal) > .09:
        return None
    early = [(stamp, label) for stamp, label in track.early_colour_votes if now-stamp <= .24]
    exact = [(stamp, label) for stamp, label in track.colour_votes if now-stamp <= .24]
    if len(early) != 1 or len(exact) != 1:
        return None
    first, proposed = early[0]
    last, colour = exact[0]
    if proposed != colour or not .045 <= last-first <= .14:
        return None
    if (last, 50) not in track.rgb_height or any(label != 50 for stamp, label in track.rgb_height if now-stamp <= .24):
        return None
    recent = [(stamp, label, strong) for stamp, label, strong in track.depth_height if now-stamp <= .22]
    if any(label != 50 for _, label, _ in recent):
        return None
    strong_times = {stamp for stamp, _, strong in recent if strong}
    if len(strong_times) < 3:
        return None
    positions = [point for stamp, point, same_slot in track.ranges if same_slot and stamp in strong_times]
    if len(positions) >= 2 and math.dist(*positions[-2:]) <= .06:
        return colour
    return None


def paired_short_measurement(track, now, hits):
    """Confirm a short sign with two registered faces, clear sweeps and matching colour."""
    if (not track.exact_site or track.height is not None or track.colour or track.lidar_seen
            or hits or sum(now-stamp <= .35 for stamp, _ in track.clear) < 4):
        return None
    depths = [(stamp, label, strong) for stamp, label, strong in track.depth_height if now-stamp <= .18]
    if len(depths) < 2:
        return None
    earlier, latest = depths[-2:]
    first, second = earlier[0], latest[0]
    if (any(label != 50 or not strong for _, label, strong in (earlier, latest))
            or not .044 <= second-first <= .10 or now-second > .02):
        return None
    faces = {stamp: point for stamp, point, exact in track.ranges
             if exact and stamp in (first, second) and now-stamp <= .12}
    if len(faces) != 2:
        return None
    if (math.dist(faces[first], faces[second]) > .038
            or max(math.dist(point, track.goal) for point in faces.values()) > .095):
        return None
    rgb = {(stamp, label) for history in (track.early_colour_votes, track.colour_votes)
           for stamp, label in history if now-stamp <= .46}
    if (len(rgb) < 2 or len({label for _, label in rgb}) != 1
            or any(now-stamp <= .25 and label != 50 for stamp, label in track.rgb_height)):
        return None
    oldest, _ = min(rgb)
    newest, colour = max(rgb)
    if now-newest <= .09 and newest-oldest >= .050:
        return colour, len(depths)
    return None


def short_colour_agreement(track, now, *, minimum, window, span, freshness):
    votes = short_colour_reads(track, now, window)
    if (len(votes) >= minimum and votes[-1][0]-votes[0][0] >= span and now-votes[-1][0] <= freshness
            and len({label for _, label in votes}) == 1):
        return votes[-1][1]
    return None


def three_short_face_centre(track, now):
    """Find three distinct views that agree at the same lag and favour one slot."""
    best = None
    for faces in track.short_colour_cues.values():
        if len(faces) < 3 or now-faces[0][0] > .04:
            continue
        latest_stamp, _, latest = faces[0]
        for lag, point in latest.items():
            earlier = [(stamp, points[lag]) for stamp, _, points in faces[1:] if lag in points]
            for i, (stamp, first) in enumerate(earlier[:-1]):
                for older, second in earlier[i+1:]:
                    if stamp-older < .035 or latest_stamp-older < .088:
                        continue
                    if max(math.dist(first, second), math.dist(first, point), math.dist(second, point)) > .075:
                        continue
                    centre = (point+first+second)/3
                    distance = math.dist(centre, track.goal)
                    if distance <= .155 and (best is None or distance < best[0]):
                        best = distance, centre
    return best[1].tolist() if best else None


def confirm_short_with_colour(track, now, hits):
    if (track.height not in (None, 50) or track.colour or track.lidar_ever_confirmed or hits
            or not (track.short_colour_cues or track.registered_short_faces)):
        return None
    if track.short_colour_cues:
        clears = [stamp for stamp, _ in track.clear if now-stamp <= .38]
        if (len(clears) >= 5 and now-clears[-1] <= .10
                and not any(now-t <= .24 and label != 50 for t, label, _ in track.depth_height)
                and not any(now-t <= .27 and label != 50 for t, label in track.rgb_height)):
            colour = short_colour_agreement(track, now, minimum=3, window=.37, span=.11, freshness=.16)
            if colour and (centre := three_short_face_centre(track, now)) is not None:
                track.position, track.exact_site, track.height, track.colour = centre, True, 50, colour
                return dict(presence=True, position=centre, slot=True, colour=colour, height=50,
                            lidar_confirmed=False, height_votes=3, evidence="coloured_three_frame_association")
    if not track.exact_site or not track.registered_short_faces:
        return None
    for faces in track.registered_short_faces.values():
        if len(faces) != 2:
            continue
        (earlier, _, previous), (latest, _, point) = faces
        if (now-latest > .04 or not .038 <= latest-earlier <= .105 or math.dist(point, previous) > .065
                or max(math.dist(point, track.goal), math.dist(previous, track.goal)) > .095
                or any(t >= earlier-.04 and label != 50 for t, label, _ in track.depth_height)
                or any(now-t <= .25 and label != 50 for t, label in track.rgb_height)):
            continue
        colour = short_colour_agreement(track, now, minimum=2, window=.32, span=.055, freshness=.15)
        if colour:
            track.height, track.colour = 50, colour
            return dict(presence=True, position=track.position, slot=True, colour=colour, height=50,
                        lidar_confirmed=False, height_votes=2, evidence="range_pair_colour_confirmation")
    return None


def vote_at(track, now, *, require_depth_after_lidar=False, consensus_depth=False, cache_height=False,
            deadline_evidence=False, lidar_association=False, paired_short=False, range_height_consensus=False,
            corroborated_depth_timing=False):
    prior = (track.position is not None, track.exact_site, track.colour, track.height, track.lidar_seen)
    track.trim(now)
    hits = track.lidar_hits()
    if len(hits) >= 3:
        track.lidar_seen = True
        track.lidar_ever_confirmed = True
        track.exact_site = True
        stamps = tuple(stamp for stamp, _ in hits)
        if stamps != track.last_lidar_centroid[0]:
            track.last_lidar_centroid = stamps, np.median([point for _, point in hits], axis=0).tolist()
        track.position = track.last_lidar_centroid[1]
    elif track.lidar_seen and not hits and len(track.clear) >= 5 and track.clear[-1][0]-track.clear[-5][0] >= .18:
        # Five recent measured clear sweeps can retire an old scan-plane
        # confirmation. Missing or blocked beams do not count as clearance.
        track.lidar_seen = False
        if (track.height or 0) > 50:
            track.height = None
    if not track.lidar_seen and len(track.ranges) >= 2:
        first, last, length = track.last_ranges
        if track.ranges[0] is not first or track.ranges[-1] is not last or len(track.ranges) != length:
            track.last_ranges = track.ranges[0], track.ranges[-1], len(track.ranges)
            # Multiple poses/frames must agree on roughly the same ground location.
            latest = track.ranges[-1][1]
            near = [(stamp, position, exact) for stamp, position, exact in track.ranges
                    if np.linalg.norm(position-latest) <= .095]
            if len(near) >= 2 and near[-1][0]-near[0][0] >= .034:
                track.position = np.median([p for _, p, _ in near], axis=0).tolist()
                track.exact_site |= sum(exact for _, _, exact in near) >= 2
    if track.lidar_seen:
        track.last_ranges = (None, None, 0)
        track.early_colour_votes.clear()
    pose_match = None
    if corroborated_depth_timing and (pair := track.short_pose_match) is not None:
        track.short_pose_match = None
        if pair[0] == now and not (track.lidar_ever_confirmed or hits):
            pose_match = pair
    if track.position is None:
        if pose_match is None:
            if corroborated_depth_timing:
                return confirm_short_with_colour(track, now, hits)
            return None
        track.position = pose_match[1].tolist()
    # A LiDAR confirmation invalidates an earlier short hypothesis.
    if track.lidar_seen and track.height == 50:
        track.height = None
    key = None
    if cache_height:
        # These histories change only by appending or expiring a prefix.
        depth, rgb = track.depth_height, track.rgb_height
        weak = track.weak_standard
        key = (len(depth), depth[0] if depth else None, depth[-1] if depth else None,
               len(rgb), rgb[0] if rgb else None, rgb[-1] if rgb else None,
               len(track.clear), len(hits), track.lidar_seen, track.lidar_ever_confirmed, track.height,
               len(weak), weak[0] if weak else None, weak[-1] if weak else None)
        if deadline_evidence:
            key += (tuple(track.position),)
        if lidar_association:
            key += (hits[-1][0] if hits else None,)
        if range_height_consensus:
            key += (track.colour, track.associated_clearance)
        if corroborated_depth_timing:
            key += (track.exact_site, hits[0][0] if hits else None, hits[-1][0] if hits else None)
        if track.standard_edges:
            key += (track.standard_edges[-1][0],)
    if cache_height and key == track.last_height_vote[0]:
        height, observations = track.last_height_vote[1]
    else:
        height, observations = height_vote(track, require_depth_after_lidar=require_depth_after_lidar,
                                           consensus_depth=consensus_depth, deadline_evidence=deadline_evidence,
                                           lidar_association=lidar_association, range_height_consensus=range_height_consensus,
                                           corroborated_depth_timing=corroborated_depth_timing)
        if cache_height:
            track.last_height_vote = key, (height, observations)
    if height:
        track.height = height
    # A late colour frame must not complete a stored short hypothesis whose
    # supporting height votes have expired. The slot remains provisional.
    if track.height != 50 or height == 50:
        if colour := majority(track.colour_votes, 3 if track.colour is None else 4):
            # A different colour can come from a farther object on the same ray.
            # Reconfirm the height before replacing a complete classification.
            changing_colour = track.colour is not None and colour != track.colour
            if not changing_colour or track.height is None or height == track.height:
                track.colour = colour
    # An exact depth association and a current short vote must agree before
    # earlier RGB frames can contribute. At least one exact-slot RGB frame
    # must independently agree with the resulting multi-frame colour vote.
    if track.exact_site and height == 50 and not track.colour and track.early_colour_votes:
        combined = (*track.early_colour_votes, *track.colour_votes)
        if (colour := majority(combined, 3)) and any(label == colour for _, label in track.colour_votes):
            track.colour = colour
            track.early_colour_votes.clear()
        elif deadline_evidence and (colour := corroborated_short_colour(track, now)):
            track.colour = colour
            track.early_colour_votes.clear()
    if paired_short and (measurement := paired_short_measurement(track, now, hits)):
        track.colour, observations = measurement
        track.height = 50
        return dict(presence=True, position=track.position, slot=True, colour=track.colour,
                    height=50, lidar_confirmed=False, height_votes=observations, evidence="paired_short")
    if pose_match is not None:
        _, point, colour = pose_match
        if (track.height in (None, 50) and track.colour in (None, colour)
                and not (track.exact_site and track.height == 50 and track.colour)):
            track.position, track.exact_site, track.colour, track.height = point.tolist(), True, colour, 50
            return dict(presence=True, position=track.position, slot=True, colour=colour, height=50,
                        lidar_confirmed=False, height_votes=2, evidence="shared_depth_timing")
    if corroborated_depth_timing and (event := confirm_short_with_colour(track, now, hits)):
        return event
    present = True
    state = (present, track.exact_site, track.colour, track.height, track.lidar_seen)
    if state == prior:
        return None
    return dict(presence=present, position=track.position, slot=track.exact_site, colour=track.colour,
                height=track.height, lidar_confirmed=track.lidar_seen, height_votes=observations)


def record_standard_edge(track, width, side, now, *, range_height_consensus=False):
    if (range_height_consensus and width.get('weak_standard') and width.get('position_supported')
            and width['score'] >= .65 and width['columns'] >= 5 and width['points'] >= 22
            and width['measured_clearing_columns'] >= width['columns'] and width['coverage'] <= .12):
        offset = width['offset_mm']
        if math.hypot(*offset) <= 175:
            track.associated_clearance = now, tuple(coordinate+delta/1000 for coordinate, delta in zip(track.goal, offset))
    if ((top := width.get('repeated_standard_top')) is None or not width['position_supported']
            or width['points'] < 20 or width['score'] < .58):
        return
    point = track.goal + np.asarray(width['offset_mm']) / 1000
    hits = track.lidar_hits()
    if len(hits) < 3 or now-hits[-1][0] > .13 or math.dist(point, track.position) > .20:
        return
    if track.standard_edges is None:
        track.standard_edges = deque(maxlen=2)
    track.standard_edges.append((now, point, bool(width.get('weak_standard')), top, side))


def anchor_short_range(track, observation, sites, now):
    latest, exact, label, strong = observation
    if (not (exact and strong and label == 50) or track.exact_site
            or track.lidar_seen or len(track.lidar_hits()) >= 2):
        return False
    own_distance = math.dist(latest, track.goal)
    if own_distance > .080:
        return False
    if any(label != 50 and now-stamp <= .20 for stamp, label, _ in track.depth_height):
        return False
    earlier_stamp = next((stamp for stamp, label, strong in reversed(track.depth_height)
                          if strong and label == 50 and .035 <= now-stamp <= .14), None)
    for index, (stamp, point, exact) in enumerate(track.ranges):
        if stamp != earlier_stamp or exact:
            continue
        earlier_distance = math.dist(point, track.goal)
        if earlier_distance > .130 or math.dist(latest, point) > .090:
            return False
        others = [site for site in sites if math.dist(site, track.goal) > .001]
        if (min((math.dist(latest, site) for site in others), default=math.inf) - own_distance >= .070
                and min((math.dist(point, site) for site in others), default=math.inf) - earlier_distance >= .018):
            track.ranges[index] = (stamp, point, True)
            return True
        return False
    return False


def anchor_short_far_background(track, width, observation, sites, side, now):
    if (observation[2] != 50 or track.exact_site or track.colour or track.lidar_hits()
            or width['clearing_columns'] < 3 or width['points'] < 9 or width['score'] < .60):
        return False
    latest, exact, _, strong = observation
    prior = track.far_background_face
    track.far_background_face = now, latest, side
    if (strong or not exact or math.dist(latest, track.goal) > .075 or width['points'] < 13
            or width['clearing_columns'] < 4 or width['measured_clearing_columns'] != 0
            or not prior or not .035 <= now-prior[0] <= .095 or side != prior[2]
            or math.dist(latest, prior[1]) > .080 or len(track.clear) < 3):
        return False
    if any(label != 50 and now-stamp <= .18 for stamp, label, _ in track.depth_height):
        return False
    alternatives = [slot for slot in sites if math.dist(slot, track.goal) > .001]
    if any(min((math.dist(point, alt) for alt in alternatives), default=math.inf)
           - math.dist(point, track.goal) < lead for point, lead in ((latest, .070), (prior[1], .045))):
        return False
    for index, (stamp, point, exact) in enumerate(track.ranges):
        if stamp == prior[0] and not exact and math.dist(point, track.goal) <= .130:
            track.ranges[index] = (stamp, point, True)
            track.far_background_prompt_s = now
            return True
    return False


def short_reprojection_pending(track, now, *, retain_rgb=False):
    if (track.exact_site or track.lidar_seen or track.lidar_hits()
            or sum(now-stamp <= .35 for stamp, _ in track.clear) < 4):
        return False
    rgb_heights = [(stamp, height) for stamp, height in track.rgb_height if now-stamp <= .32]
    if (len(rgb_heights) >= 2 and all(height == 50 for _, height in rgb_heights)
            and rgb_heights[-1][0]-rgb_heights[0][0] >= .045):
        colours = {choice for history in (track.early_colour_votes, track.colour_votes)
                   for stamp, choice in history if now-stamp <= .32}
        if len(colours) == 1:
            return True
    if not retain_rgb:
        return False
    retained = [height for stamp, height in track.rgb_height if now-stamp <= .48]
    if retained != [50]:
        return False
    votes = short_colour_reads(track, now, .48)
    return (len(votes) >= 2 and len({colour for _, colour in votes}) == 1
            and .045 <= votes[-1][0]-votes[0][0] <= .25 and now-votes[-1][0] <= .42)


def short_pose_candidates(run, received, pose, goal, offset):
    world = goal+np.asarray(offset)/1000
    local = (world-pose[0])@rotation(-pose[1])
    others = run.template_slots[np.linalg.norm(run.template_slots-goal, axis=1) > .001]
    for lag in (.080, .100):
        earlier, _ = run.pose(received-lag, received)
        if earlier is None:
            continue
        point = earlier[0]+local@rotation(earlier[1])
        distance = math.dist(point, goal)
        margin = min((math.dist(point, other) for other in others), default=math.inf)-distance
        yield lag, point, distance, margin


def reproject_short_face(run, received, pose, goal, offset):
    alternatives = ((distance, point) for _, point, distance, margin in short_pose_candidates(run, received, pose, goal, offset)
                    if distance <= .090 and margin >= .035)
    return min(alternatives, key=lambda item:item[0], default=(None, None))[1]


def note_short_colour_cue(track, side, index, now, candidates, metrics):
    projections = {lag: point for lag, point, distance, margin in candidates if distance <= .19 and margin >= .125}
    if not projections:
        return
    if track.short_colour_cues is None:
        track.short_colour_cues = {}
    frames = track.short_colour_cues.get(side, ())
    if frames and not (track.depth_prompt_checked or track.short_history_checked or track.colour):
        stamp, sequence, previous = frames[0]
        if (.035 <= now-stamp <= .12 and sequence != index
                and any(lag in previous and math.dist(point, previous[lag]) <= .075
                        for lag, point in projections.items())):
            track.depth_prompt_s = now
            metrics["earlier_rgb_prompt"] += 1
    remaining = [old for old in frames if .030 <= now-old[0] <= .21 and index != old[1]]
    track.short_colour_cues[side] = [(now, index, projections), *remaining[:4]]


def remember_registered_short_face(track, side, now, index, point):
    if track.registered_short_faces is None:
        track.registered_short_faces = {}
    frames = track.registered_short_faces.get(side)
    if frames is None:
        frames = track.registered_short_faces[side] = deque(maxlen=2)
    if not frames or frames[-1][1] != index:
        frames.append((now, index, point))


def associate_short_background_pair(track, side, index, now, candidates):
    """Associate two short depth faces with one site using the same sensor lag."""
    if any(now-stamp <= .22 and label != 50 for stamp, label, _ in track.depth_height):
        return None

    projections = {
        lag: (point, distance)
        for lag, point, distance, margin in candidates
        if distance <= .170 and margin >= .090
    }
    if not projections:
        return None
    previous = track.short_background_faces.get(side)
    track.short_background_faces[side] = now, index, projections
    if not previous or previous[1] == index or not .030 <= now-previous[0] <= .120:
        return None

    best = None
    close_pair = None
    for lag, (point, distance) in projections.items():
        if distance > .095 or lag not in previous[2]:
            continue
        earlier, earlier_distance = previous[2][lag]
        span = math.dist(point, earlier)
        combined = distance+earlier_distance
        if span <= .080 and (best is None or combined < best[0]):
            best = combined, point, earlier
        if (span <= .060 and earlier_distance <= .095 and
                (close_pair is None or combined < close_pair[0])):
            close_pair = combined, point, earlier
    if best is None:
        return None

    earlier_stamp, sequence, _ = previous
    for i, (stamp, _, exact) in enumerate(track.ranges):
        if stamp == earlier_stamp:
            if exact:
                return None
            track.ranges[i] = stamp, best[2], True
            track.far_background_prompt_s = now
            return best[1]
    if (close_pair is None or not .040 <= now-earlier_stamp <= .105
            or any(now-stamp < .23 and label != 50 for stamp, label, _ in track.depth_height)):
        return None
    # The older frame had a short face but no nominal slot. Carry its evidence
    # forward now that two distinct frames agree at the same sensor lag.
    _, point, earlier = close_pair
    insort(track.ranges, (earlier_stamp, earlier, True), key=lambda item: item[0])
    insort(track.depth_height, (earlier_stamp, 50, False), key=lambda item: item[0])
    remember_registered_short_face(track, side, earlier_stamp, sequence, earlier)
    track.far_background_prompt_s = now
    return point


def short_colour_reads(track, now, window):
    return sorted({(stamp, label) for history in (track.early_colour_votes, track.colour_votes)
                   for stamp, label in history if now-stamp <= window})


def short_pose_pair_colour(track, now):
    """Require independent RGB and LiDAR evidence before revisiting registration."""
    if (not track.rgb_height or track.lidar_ever_confirmed or track.lidar_hits()
            or track.colour or track.height not in (None, 50)):
        return None
    heights = {label for stamp, label in track.rgb_height if now-stamp <= .43}
    if heights != {50} or any(now-stamp <= .24 and label != 50 for stamp, label, _ in track.depth_height):
        return None
    clears = [stamp for stamp, _ in track.clear if now-stamp <= .38]
    if len(clears) < 4 or now-clears[-1] > .10 or clears[-1]-clears[0] < .15:
        return None
    votes = short_colour_reads(track, now, .43)
    if (len(votes) >= 2 and len({colour for _, colour in votes}) == 1
            and .045 <= votes[-1][0]-votes[0][0] <= .29 and now-votes[-1][0] <= .29):
        return votes[-1][1]
    return None


def associate_short_pose_pair(run, track, now, side, colour, received, pose, width):
    """Test whether two distinct depth frames agree at one sensor lag."""
    projections = {lag: point for lag, point, distance, margin in
                   short_pose_candidates(run, received, pose, track.goal, width['offset_mm'])
                   if distance <= .093 and margin >= .037}
    if track.short_pose_faces is None or track.short_pose_faces[0] != side:
        track.short_pose_faces = side, deque(maxlen=4)
    frames = track.short_pose_faces[1]
    while frames and now-frames[0][0] > .135:
        frames.popleft()
    best = None
    for stamp, score, previous_colour, previous in frames:
        if now-stamp < .032 or colour != previous_colour or max(score, width['score']) < .70:
            continue
        for lag, point in projections.items():
            if lag in previous and math.dist(point, previous[lag]) <= .055:
                centre = (point+previous[lag])*.5
                distance = math.dist(centre, track.goal)
                if best is None or distance < best[0]:
                    best = distance, centre
    if projections and (not frames or frames[-1][0] < now):
        frames.append((now, width['score'], colour, projections))
    if best is not None:
        track.short_pose_match = now, best[1], colour
        return best[1]
    return None


def recheck_lidar_depth_pose(run, side, index, track, pose, codes, floor, policy, now, result):
    if (track.height is not None or not track.colour or not track.exact_site or not track.lidar_seen
            or track.position is None or (result and result[2] in (100, 150))
            or math.dist(pose[0], track.goal) > 1.55 or now-track.last_depth_pose_recheck < .045):
        return result
    heights = track.rgb_height
    if (len(heights) < 2 or now-heights[-1][0] > .27 or heights[-1][0]-heights[0][0] < .060
            or heights[0][1] not in (100, 150) or any(label != heights[0][1] for _, label in heights)):
        return result
    hits = track.lidar_hits()
    if len(hits) < 4 or now-hits[-1][0] > .13 or math.dist(track.position, track.goal) > .060:
        return result
    received = run.depth[side][0][index]
    shifted, _ = run.pose(received-.080, received)
    if shifted is None:
        return result
    track.last_depth_pose_recheck = now
    alternate = policy.prepare_depth(run, codes, floor, shifted, side)
    policy.metrics['second_pose_queries'] += 1
    trial = depth_observation(run, side, index, track.goal, shifted, codes, floor, frame=alternate,
                              policy=policy, track=track, now=now, record_evidence=False)
    if (trial and trial[2] == heights[0][1] and trial[3]
            and math.dist(trial[0], track.goal) <= .185 and math.dist(trial[0], track.position) <= .205):
        policy.metrics['second_pose_range_votes'] += 1
        return trial
    return result


def depth_observation(run, side, index, goal, pose, codes, floor, *, frame=None, policy=None, track=None, now=0.,
                      projection=None, record_evidence=True):
    forward, lateral, mount, yaw = depth_projection(pose, goal, side) if projection is None else projection
    if not .42 <= forward <= 2.10 or abs(lateral) > .70*forward+.10:
        return None
    if policy and policy.band:
        policy.metrics['depth_band_queries'] += 1
        return frame.observe(forward, lateral, goal, run.template_slots)
    if frame is None:
        area, axial, above = depth_neighbourhood(codes, pose, goal, side, floor, {}, radius_m=.25)
        if above.sum() < 6:
            return None
        origin = pose[0]+mount@rotation(pose[1])
        near = above & (np.hypot(axial-forward, axial*U-lateral) <= .20)
    else:
        masks = frame.masks(forward, lateral)
        if masks is None:
            return None
        above, near = masks
        origin, axial = frame.origin, frame.axial
        area = dict(target_forward_m=forward, target_lateral_m=lateral, floor_coefficients=frame.coefficients)
    if policy:
        policy.metrics["depth_contrast_calls"] += 1
    check_short = bool(record_evidence and policy and policy.depth_pose_recheck and track is not None
                       and short_reprojection_pending(track, now, retain_rgb=policy.corroborated_depth_timing))
    pair_colour = (short_pose_pair_colour(track, now) if record_evidence and policy
                   and policy.corroborated_depth_timing and track is not None else None)
    check_background = bool(record_evidence and policy and policy.corroborated_depth_timing and track is not None
                            and not (track.exact_site or track.colour or track.lidar_ever_confirmed or track.lidar_hits()))
    width = depth_contrast_shape(codes, axial, above, area, origin, pose[1]+yaw, goal,
                                 slots=run.template_slots, frame=frame,
                                 measure_weak_standard=bool(policy and policy.standard_clearance and track.lidar_seen
                                                            and track.height is None),
                                 measure_repeated_standard=bool(policy and policy.earlier_range_evidence),
                                 check_short_association=check_short or bool(pair_colour),
                                 check_short_background=check_background)
    if policy and (policy.width_only or policy.no_footprint):
        if record_evidence and policy.earlier_range_evidence and track.lidar_seen and track.height is None:
            record_standard_edge(track, width, side, now, range_height_consensus=policy.range_height_consensus)
        if record_evidence and policy.history_colour:
            policy.note_depth_prompt(track, width, now, side)
        if (pair_colour and width.get('short_face_before_slot_check') and width['score'] >= .62
                and (width.get('height_class') in (None, 'short'))
                and (not track.exact_site or math.hypot(*width['offset_mm']) > 95)):
            policy.metrics['temporal_short_faces'] += 1
            point = associate_short_pose_pair(run, track, now, side, pair_colour, run.depth[side][0][index], pose, width)
            if point is not None:
                return point, True, 50, True
        if (check_short and width.get('short_face_before_slot_check') and width['score'] >= .65
                and (width.get('height_class') != 'short' or math.hypot(*width['offset_mm']) > 95)):
            point = reproject_short_face(run, run.depth[side][0][index], pose, goal, width['offset_mm'])
            if point is not None:
                policy.metrics['short_range_registered'] += 1
                return point, True, 50, True
        label = width.get('height_class')
        short_background = False
        if check_background and label in (None, 'short') and width.get('short_face_with_far_background'):
            clears = track.clear
            short_background = len(clears) >= 4 and now-clears[-4][0] <= .35 and now-clears[-1][0] <= .10
            if short_background:
                received = run.depth[side][0][index]
                candidates = tuple(short_pose_candidates(run, received, pose, goal, width['offset_mm']))
                note_short_colour_cue(track, side, index, now, candidates, policy.metrics)
                point = associate_short_background_pair(track, side, index, now, candidates)
                if point is not None:
                    policy.metrics['paired_far_background_returns'] += 1
                    remember_registered_short_face(track, side, now, index, point)
                    return point, True, 50, False
        if not label:
            if policy.standard_clearance and track.lidar_seen and width.get('weak_standard'):
                # The isolated higher return disqualifies a normal height vote.
                # Only retain supplemental clearance for an independently qualified slot.
                policy.metrics['weak_standard_frames'] += 1
                return goal, False, 100, None
            if not (policy.early_band_position and width.get('position_supported') and width['score'] >= .45):
                return None
            offset = np.asarray(width['offset_mm'])/1000
            if np.linalg.norm(offset) > .095:
                return None
            if frame is not None and track is not None and not track.lidar_seen:
                proposed_forward, proposed_lateral = np.array([forward, lateral]) + offset @ rotation(-pose[1]-yaw)
                if not frame.raised_position_support(proposed_forward, proposed_lateral):
                    return None
            return goal+offset, True, None, False
        offset = np.asarray(width['offset_mm'])/1000
        strong = (width['upper_separation'] >= .65 and width['coverage'] >= .37) if label == 'tall' else (
            width['clearing_columns'] >= 3 and width['measured_clearing_columns'] >= 1 and width['points'] >= 10)
        observation = goal+offset, bool(np.linalg.norm(offset) <= .095), CLASSES[label], strong
        if short_background and observation[1] and observation[2] == 50:
            remember_registered_short_face(track, side, now, index, observation[0])
        if record_evidence and policy.far_background_prompt and anchor_short_far_background(
                track, width, observation, run.template_slots, side, now):
            policy.metrics['associated_far_background_returns'] += 1
        return observation
    if policy and policy.contrast_sufficient(width):
        policy.metrics["depth_footprint_skipped"] += 1
        label = width["height_class"]
        return goal+np.asarray(width["offset_mm"])/1000, True, CLASSES[label], label == "tall"
    if policy and track is not None and policy.skip_settled_fit(width, track, side, now):
        policy.metrics["depth_footprint_skipped"] += 1
        return None
    if policy:
        policy.metrics["depth_footprint_calls"] += 1
    fit = depth_area_shape(codes, axial, near, area, origin, pose[1]+yaw, goal, run.island,
                           slots=run.template_slots, frame=frame)
    valid_fit = (fit.get("placement_score", 0) >= .48 and not fit.get("ambiguous_slot")
                 and fit.get("points", 0) >= 7 and fit.get("floor_columns", 0) >= 2)
    class_fit = fit.get("height_class") if valid_fit and fit["margin"] >= .085 else None
    class_width = width.get("height_class")
    strong = (bool(class_fit) and fit["margin"] >= .14 and fit.get("upper_conflict", 2) <= 1
              and fit["clearing_columns"] >= max(3, fit["columns"]-1))
    if valid_fit and fit.get("tall_lower_bound"):
        label, strong = "tall", True
    elif class_fit and class_width and class_fit != class_width:
        label, strong = None, False
    else:
        label = class_fit or class_width
        strong = strong or (class_width == "tall" and width["coverage"] >= .37)
    if valid_fit:
        centre = goal+np.asarray(fit["offset_mm"])/1000
    elif class_width and width["points"] >= 8:
        centre = goal+np.asarray(width["offset_mm"])/1000
    else:
        return None
    distance = np.linalg.norm(centre-goal)
    return centre, bool(distance <= .095), CLASSES.get(label), bool(strong)


def rgb_observation(features, index, target):
    row = features.rgb(index, target, prefer_floor=True)
    if not row:
        return None, None
    floor, face = row["floor"], row["face"]
    floor_colour = floor.get("colour")
    face_colour = face.get("colour") if face.get("contrast", 0) >= .11 and abs(face.get("lateral_mm", 99)) <= 20 else None
    colour = floor_colour or face_colour
    floor_height = accepted_floor_height(floor)
    face_height = face.get("height_class") if face_colour == colour else None
    return colour, CLASSES.get(floor_height or face_height)


def search(run, *, require_depth_after_lidar=False, consensus_depth=False, policy=None):
    features = Features(run, cropped_rgb=bool(policy and policy.cropped_rgb), quick_floor=bool(policy and policy.rgb_fast))
    targets = list(run.targets)
    centres = np.asarray(list(run.targets.values()))
    tracks = [SlotTrack(goal) for goal in centres]
    published = {target: [] for target in targets}
    stats = Counter()
    feed = getattr(run, "live_events", None)
    slot_evidence = getattr(run, 'recorded_slot_evidence', None)
    pruning = policy.gate_pruning(targets) if policy else None
    recent_rgb = deque(maxlen=4)
    blocked = set()
    live_signs = getattr(run, 'navigation_signs', None)
    short_rgb = live_signs is not None and policy is not None and getattr(policy, 'short_seat_rgb', False)
    floor_clearance = getattr(live_signs, 'measured_floor', None) if short_rgb else None
    floor_mask = seat_volume_mask if getattr(policy, 'short_seat_volume_clearance', False) else seat_floor_mask
    bay_slots = tuple(i for i, target in enumerate(targets) if target.startswith('bottom_60_'))
    map_generation = None
    for now, source, index in feed() if feed else arrivals(run):
        stats[source] += 1
        if live_signs is not None and live_signs.generation != map_generation:
            map_generation = live_signs.generation
            tracks = [SlotTrack(goal) for goal in centres]
            recent_rgb.clear()
            blocked.clear()
        if source == "rgb":
            frame = run.camera[index]
            pose, _ = run.rgb_pose(frame.stamp, now)
            if pose is not None and policy and policy.history_colour:
                recent_rgb.append((now, index, pose))
        elif source == "lidar":
            pose, _ = run.pose(run.times["lidar"][index], now)
        else:
            pose, _ = run.depth_pose(source, index)
        if pose is None:
            stats[f"{source}_without_pose"] += 1
            if feed and source == "lidar":
                run.relative_presence(now, index)
            continue
        if feed and source == "lidar":
            run.relative_tracker.recent.clear()
        distances = np.linalg.norm(camera_origins(run, pose)[1:, None, :]-centres[None, :, :], axis=2).min(axis=0)
        for i, dist in enumerate(distances):
            if dist < .88:
                tracks[i].approached = True
            if tracks[i].approached and dist > 1.0:
                tracks[i] = SlotTrack(centres[i])
                event = dict(t=now-run.start, reset=True)
                if feed:
                    run.publish(targets[i], event, now)
                else:
                    published[targets[i]].append(event)
                if pruning:
                    blocked = pruning.excluded(tracks)
        active = np.flatnonzero((distances >= .52) & (distances <= 2.15))
        bay_active = ()
        if (live_signs is not None and source in ('lidar', 'rgb')
                and 1.15 <= pose[0][0] <= 2.20 and .06 <= pose[0][1] <= .36):
            bay_active = tuple(i for i in bay_slots if distances[i] < .52)
            if bay_active:
                active = sorted(set(active).union(bay_active))
        if feed and source == "rgb" and policy and policy.rgb_fast:
            # A short sign with a range and height can be waiting on colour
            # alone. Serve these votes before the frame's unrelated audits.
            active = sorted(active, key=lambda i: not (tracks[i].exact_site and tracks[i].height == 50
                                                       and tracks[i].colour is None))
        if short_rgb and source == "rgb":
            # Use the calibrated sparse patch only on nearby unresolved seats.
            eligible = [int(i) for i in np.flatnonzero((distances >= .32) & (distances <= 1.10))
                        if live_signs.depth_recheck_allowed(targets[i])
                        and targets[i] not in live_signs.depth_clear_slots]
            for i in sorted(eligible, key=distances.__getitem__)[:4]:
                vote = -1 if tracks[i].height else seat_background_vote(run, pose, index, centres[i])
                policy.metrics["short_seat_rgb_queries"] += 1
                policy.metrics["short_seat_rgb_background_support"] += int(vote > 0)
                live_signs.short_rgb_vote(targets[i], vote, now)
        projections = None
        if source == "lidar":
            if slot_evidence is not None:
                witness = slot_evidence.get(index)
                if witness is None:
                    continue
                hits = witness.hits
            else:
                sweep, _ = run.registered_sweep(index)
                if sweep is None:
                    continue
                origins, directions, ranges = sweep[0]
                if policy and policy.native_kernels is not None:
                    lidar_active = active
                    if live_signs is not None:
                        ground_range = np.linalg.norm(centres-np.median(origins, axis=0), axis=1)
                        lidar_active = np.union1d(active, np.flatnonzero((ground_range >= .16) & (ground_range <= 1.65)))
                    hits, clear_in_sweep = sweep_evidence(policy.native_kernels, sweep[0], centres, lidar_active)
                else:
                    hits = june_hits(origins+directions*ranges[:, None], centres, np.median(origins, axis=0))
                if policy and policy.fast_masks and policy.native_kernels is None:
                    no_hits = [int(i) for i in active if i not in hits]
                    clear_in_sweep = {i for i, clear in zip(no_hits, clear_slots(sweep[0], centres[no_hits])) if clear}
            if live_signs is not None and policy and policy.native_kernels is not None and slot_evidence is None:
                live_signs.sightlines(targets, lidar_active, hits, clear_in_sweep, now)
        elif source != "rgb":
            depth_candidates = ()
            if policy and policy.refined:
                _, _, mount, yaw = depth_projection(pose, pose[0], source)
                projections = (centres-pose[0]-mount@rotation(pose[1]))@rotation(-pose[1]-yaw)
                front, lateral = projections.T
                visible = (.42 <= front) & (front <= 2.10) & (abs(lateral) <= .70*front+.10)
                active = [i for i in active if visible[i] and i not in blocked]
                if live_signs is not None:
                    depth_candidates = [int(i) for i in np.flatnonzero(
                        (.22 <= front) & (front <= 1.47) & (abs(lateral) <= .70*front))
                        if live_signs.depth_recheck_allowed(targets[i])]
                if not active and not depth_candidates:
                    continue
            codes, floor, floor_state = policy.floor(run, source, index, now) if policy else run.cluster_floor(source, index)
            depth_frame = policy.prepare_depth(run, codes, floor, pose, source) if policy else None
            if floor_state in ('current', 'recent fit, checked'):
                for i in depth_candidates:
                    evidence = seat_depth_evidence(depth_frame, centres[i], corroboration=short_rgb)
                    through, foreground = evidence[:2]
                    live_signs.depth_sightline(targets[i], through, foreground, now)
                    if short_rgb:
                        live_signs.short_depth_corroboration(targets[i], *evidence[2:], now)
                        if floor_clearance is not None and not evidence[3]:
                            mask = floor_mask(depth_frame, centres[i])
                            floor_clearance(targets[i], mask, now)
        for i in active:
            if source != 'lidar' and i in blocked:
                policy.metrics[f'{source}_gate_pruned'] += 1
                continue
            track = tracks[i]
            target = targets[i]
            if source == "lidar":
                hit = hits.get(target if slot_evidence is not None else i)
                track.lidar.append((now, hit))
                if hit is None:
                    if slot_evidence is not None:
                        clear = target in witness.clear
                    elif policy and policy.fast_masks:
                        clear = i in clear_in_sweep
                    else:
                        clear = lidar_evidence(sweep[0], track.goal,
                                              shortlist=bool(policy and policy.lidar_shortlist))["action"] == "clear_plane"
                    if clear:
                        track.clear.append((now, True))
            elif source == "rgb":
                colour = height = None
                if i in bay_active:
                    hits = [(stamp, point) for stamp, point in track.lidar_hits() if 0 <= now-stamp <= .30]
                    if len(hits) >= 3 and now-hits[-1][0] <= .15:
                        centre = np.median([point for _, point in hits], axis=0)
                        if sum(math.dist(point, centre) <= .035 for _, point in hits) >= 3:
                            colour = bay_sign_colour(run, pose, index, track.goal)
                if not colour:
                    if distances[i] < .52:
                        continue
                    # Search camera bearings where recent range evidence suggests a sign.
                    if not (track.position is not None or track.lidar_hits() or track.ranges):
                        continue
                    if policy:
                        if policy.refined and not track.exact_site:
                            policy.early_colour(run, pose, index, track, now)
                            continue
                        colour, height = policy.rgb(run, pose, features, index, target, track, now, rgb_observation)
                    else:
                        colour, height = rgb_observation(features, index, target)
                if colour:
                    track.colour_votes.append((now, colour))
                if height:
                    track.rgb_height.append((now, height))
            else:
                observation = depth_observation(run, source, index, track.goal, pose, codes, floor,
                                                frame=depth_frame, policy=policy, track=track, now=now,
                                                projection=(*projections[i], mount, yaw) if projections is not None else None)
                if policy and policy.depth_pose_recheck:
                    observation = recheck_lidar_depth_pose(run, source, index, track, pose, codes, floor,
                                                           policy, now, observation)
                if policy and policy.history_colour:
                    policy.revisit_short_images(run, features, target, track, observation, now, recent_rgb, rgb_observation)
                if observation is None and not (track.standard_edges and track.standard_edges[-1][0] == now):
                    continue
                if observation is not None:
                    if policy and policy.earlier_range_evidence and anchor_short_range(
                            track, observation, centres, now):
                        policy.metrics['anchored_short_returns'] += 1
                    position, exact, height, strong = observation
                    if strong is None:
                        track.weak_standard.append(now)
                    else:
                        track.ranges.append((now, position, exact))
                        if height:
                            track.depth_height.append((now, height, strong))
            if event := vote_at(track, now, require_depth_after_lidar=require_depth_after_lidar,
                                consensus_depth=consensus_depth, cache_height=bool(policy and policy.rgb_fast),
                                deadline_evidence=bool(policy and policy.deadline_evidence),
                                lidar_association=bool(policy and policy.lidar_association),
                                paired_short=bool(policy and policy.paired_short),
                                range_height_consensus=bool(policy and policy.range_height_consensus),
                                corroborated_depth_timing=bool(policy and policy.corroborated_depth_timing)):
                if getattr(policy, 'range_colour', False):
                    policy.short_colour(track, centres, now, event)
                if event.get('evidence') == 'paired_short':
                    policy.metrics['paired_short_decisions'] += 1
                if event.get('evidence') == 'shared_depth_timing':
                    policy.metrics['shared_short_projection'] += 1
                event = dict(t=now-run.start, **event)
                if feed:
                    run.publish(target, event, now, source)
                else:
                    published[target].append(event)
        if source == 'lidar' and pruning:
            blocked = pruning.excluded(tracks)
    return dict(slots={target: p.tolist() for target, p in run.targets.items()}, published=published, samples=dict(stats))


def state_at(events, start, cutoff):
    """Keep only a live track that published during this observation interval."""
    state = None
    for event in events:
        if event["t"] > cutoff:
            break
        if event["t"] >= start:
            state = None if "reset" in event else event
    return state


def relative_scoring_points(events, path):
    """Use the evaluation pose solely to locate body-relative publications."""
    if not events:
        return [], 0
    offset, _ = clock_offset(json.loads((path/"clock-exchanges.json").read_bytes()))
    reference = read_pose(path, offset, .125)
    located = []
    for event in events:
        if pose := pose_at(reference, event["capture_s"]):
            point = pose[0]+np.asarray(event["xy_robot_m"])@rotation(pose[1])
            located.append((event, point))
    return located, len(events)-len(located)


def score_arrivals(result, layout, windows, relative=()):
    # Reuse the frozen assessment geometry. Feed the old scorer an empty
    # publication stream to retrieve the same slot-to-approach mapping.
    empty = {target: [] for target in result["slots"]}
    mapped = score(dict(slots=result["slots"], published=empty), layout, windows)
    counts = Counter()
    for row in mapped["approaches"]:
        start, end = row["approach_start_s"], row["deadline_s"]
        slot = row["slot_id"]
        state = state_at(result["published"][slot], start, end)
        kind = "occupied" if row["truth"] else "empty"
        if row["truth"]:
            goal = np.asarray(result["slots"][slot])
            # An approximate report is matched to the nearest physical sign
            # during scoring only. A neighbouring sign cannot count twice.
            nearby = []
            for events in result["published"].values():
                report = state_at(events, start, end)
                if report is None:
                    continue
                point = np.asarray(report["position"])
                error = float(np.linalg.norm(point-goal))
                if error <= .24 and min(layout, key=lambda key: np.linalg.norm(point-layout[key][:2])) == row["target"]:
                    nearby.append((error, report))
            for event, point in relative:
                if start <= event["t"] <= end and float(np.linalg.norm(point-goal)) <= .24:
                    if min(layout, key=lambda key: np.linalg.norm(point-layout[key][:2])) == row["target"]:
                        nearby.append((float(np.linalg.norm(point-goal)), dict(event, source="body-relative range")))
            match = min(nearby, key=lambda pair: pair[0], default=None)
            row["presence"] = (dict(match[1], match_error_m=match[0]) if match else None)
            counts["presence_correct" if match else "presence_unresolved"] += 1
            if match and (state is None or not state["slot"]):
                counts["presence_without_exact_slot"] += 1
            recorded = [event for event in result["published"][slot] if start <= event["t"] <= end
                        and event.get("slot") and event.get("colour") and event.get("height")]
            if any([event["colour"], event["height"]] != row["truth"] for event in recorded):
                counts["occupied_wrong_joint_before_deadline"] += 1
            heights = [event["height"] for event in recorded]
            if any(a != b for a, b in zip(heights, heights[1:])):
                counts["occupied_height_changed_before_deadline"] += 1
        result_at_cutoff = dict.fromkeys(KEYS)
        if state is not None and state["slot"]:
            values = (True, state["colour"], state["height"],
                      [state["colour"], state["height"]] if state["colour"] and state["height"] else None)
            for key, value in zip(KEYS, values):
                if value is not None:
                    result_at_cutoff[key] = dict(value=value, time_s=state["t"])
        row["result"] = result_at_cutoff
        row["evidence_state"] = state
        counts[kind] += 1
        for key, status in outcomes(row, result_at_cutoff):
            counts[f"{kind}_{key}_{status}"] += 1
    empty_slots = set(result["slots"])-{min(result["slots"], key=lambda slot: np.linalg.norm(
        np.asarray(result["slots"][slot])-truth[:2])) for truth in layout.values()}
    for slot, events in result["published"].items():
        full = [event for event in events if event.get("slot") and event.get("colour") and event.get("height")]
        assert all(event["lidar_confirmed"] for event in events if (event.get("height") or 0) > 50)
        if slot in empty_slots:
            counts["blank_run_slots"] += 1
            counts["blank_presence"] += any(event.get("presence") for event in events)
            counts["blank_slot"] += any(event.get("slot") for event in events)
            counts["blank_joint"] += bool(full)
    counts["body_frame_events_scored"] = len(relative)
    counts["body_frame_events_unmatched"] = int(sum(min(np.linalg.norm(point-truth[:2]) for truth in layout.values()) > .24
                                                    for _, point in relative))
    return dict(counts=dict(counts), approaches=mapped["approaches"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive-root", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--height-policy", choices=("original", "require-depth", "repeated-depth"),
                        default="original", help="Select the policy for height votes")
    parser.add_argument("--processing", choices=MODES, default="baseline")
    parser.add_argument("--early-short-colour", action="store_true",
                        help="Measure colour after two recent short-depth votes while exact slot is pending")
    parser.add_argument("--standard-clearance", action="store_true",
                        help="Test supplemental 100 mm evidence from measured clearance above the face")
    parser.add_argument("--range-colour", action="store_true",
                        help="Test colour updates supported by LiDAR or a qualified short-sign range")
    parser.add_argument("--deadline-evidence", action="store_true")
    parser.add_argument("--rgb-history", action="store_true")
    parser.add_argument("--lidar-associated-height", action="store_true")
    parser.add_argument("--earlier-range-evidence", action="store_true")
    parser.add_argument("--far-background-prompt", action="store_true")
    parser.add_argument("--paired-short", action="store_true")
    parser.add_argument("--range-height-consensus", action="store_true")
    parser.add_argument("--depth-pose-recheck", action="store_true")
    parser.add_argument("--corroborated-depth-timing", action="store_true")
    parser.add_argument("suffixes", nargs="+")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cv2.setNumThreads(1)
    for suffix in args.suffixes:
        path = next(args.archive_root.glob("eight-sign-drive-*-"+suffix))
        raw = args.output/(path.name+".decisions.json")
        if raw.exists():
            result = json.loads(raw.read_bytes())
            if result.get("height_policy", "original") != args.height_policy:
                parser.error(f"{raw} contains a different height policy. Choose another output directory.")
            if result.get("processing", "baseline") != args.processing:
                parser.error(f"{raw} contains a different processing policy. Choose another output directory.")
            if result.get("early_short_colour", False) != args.early_short_colour:
                parser.error(f"{raw} contains a different early colour policy. Choose another output directory.")
            if result.get("standard_clearance", False) != args.standard_clearance:
                parser.error(f"{raw} contains a different standard-clearance policy. Choose another output directory.")
            if result.get("range_colour", False) != args.range_colour:
                parser.error(f"{raw} contains a different range-colour policy. Choose another output directory.")
            if result.get("deadline_evidence", False) != args.deadline_evidence:
                parser.error(f"{raw} contains a different deadline-evidence policy. Choose another output directory.")
            if result.get("history_colour", False) != args.rgb_history:
                parser.error(f"{raw} contains a different RGB history policy. Choose another output directory.")
            if result.get("lidar_association", False) != args.lidar_associated_height:
                parser.error(f"{raw} contains a different height association policy. Choose another output directory.")
            if result.get("earlier_range_evidence", False) != args.earlier_range_evidence:
                parser.error(f"{raw} contains a different range evidence policy. Choose another output directory.")
            if result.get("far_background_prompt", False) != args.far_background_prompt:
                parser.error(f"{raw} contains a different background cue policy. Choose another output directory.")
            if result.get("paired_short", False) != args.paired_short:
                parser.error(f"{raw} contains a different paired short-sign policy. Choose another output directory.")
            if result.get("range_height_consensus", False) != args.range_height_consensus:
                parser.error(f"{raw} contains a different height consensus policy. Choose another output directory.")
            if result.get("depth_pose_recheck", False) != args.depth_pose_recheck:
                parser.error(f"{raw} contains a different depth pose policy. Choose another output directory.")
            if result.get("corroborated_depth_timing", False) != args.corroborated_depth_timing:
                parser.error(f"{raw} contains a different corroborated depth timing policy. Choose another output directory.")
        else:
            run = Recording(path, ANALYSIS, CALIBRATION, depth_lag_ms=60, rgb_projection="aligned",
                            pose_source="internal", search_all_slots=True)
            policy = ReplayPolicy(args.processing, two_depth_votes=args.early_short_colour,
                                  standard_clearance=args.standard_clearance, range_colour=args.range_colour,
                                  deadline_evidence=args.deadline_evidence, history_colour=args.rgb_history,
                                  lidar_association=args.lidar_associated_height,
                                  earlier_range_evidence=args.earlier_range_evidence,
                                  far_background_prompt=args.far_background_prompt, paired_short=args.paired_short,
                                  range_height_consensus=args.range_height_consensus,
                                  depth_pose_recheck=args.depth_pose_recheck,
                                  corroborated_depth_timing=args.corroborated_depth_timing)
            start = time.process_time()
            result = search(run, require_depth_after_lidar=args.height_policy != "original",
                            consensus_depth=args.height_policy == "repeated-depth", policy=policy)
            result["search_cpu_s"] = time.process_time()-start
            result["processing_metrics"] = dict(policy.metrics)
            result["processing"] = args.processing
            result["early_short_colour"] = args.early_short_colour
            result["standard_clearance"] = args.standard_clearance
            result["range_colour"] = args.range_colour
            result["deadline_evidence"] = args.deadline_evidence
            result["history_colour"] = args.rgb_history
            result["lidar_association"] = args.lidar_associated_height
            result["earlier_range_evidence"] = args.earlier_range_evidence
            result["far_background_prompt"] = args.far_background_prompt
            result["paired_short"] = args.paired_short
            result["range_height_consensus"] = args.range_height_consensus
            result["depth_pose_recheck"] = args.depth_pose_recheck
            result["corroborated_depth_timing"] = args.corroborated_depth_timing
            result["height_policy"] = args.height_policy
            start = time.process_time()
            result["body_frame"] = unregistered_presence(run)
            result["relative_cpu_s"] = time.process_time()-start
            write(raw, result)
            for fn in (Features.rgb, run.image, run.floor_rgb, run.depth_floor_sample, run.registered_sweep):
                fn.cache_clear()
        windows = json.loads(DEADLINES.read_bytes())["runs"][path.name]["opportunities"]
        layout = json.loads((ANALYSIS/"station-line-geometry.json").read_bytes())["layout"]
        relative, unscorable = relative_scoring_points(result.get("body_frame", []), path)
        evaluated = score_arrivals(result, layout, windows, relative)
        evaluated["counts"]["body_frame_events_unscored"] = unscorable
        write(args.output/(path.name+".scores.json"), evaluated)
        print(suffix, evaluated["counts"], flush=True)


if __name__ == "__main__":
    main()
