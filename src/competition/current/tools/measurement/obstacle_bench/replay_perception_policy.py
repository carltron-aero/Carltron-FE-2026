"""Experimental frame processing and range-led RGB policies for offline replay."""

from collections import Counter, deque
import math

import cv2
import numpy as np

from analyze_obstacle_height import FX
from depth_height_templates import rectangle_entries
from lidar_led_perception import BandFloor, GatePruning, WidthBandFrame, lower_rgb_colour
from native_slot_kernels import library
from score_survey_frames import depth_projection, rotation
from sign_height_observation import colour_scores, near_face, projected_columns, sample_rgb
from sparse_camera_colour import sample_native_patch
from survey_floor_contrast import box_distances, green_sign_strength
from survey_perception_models import LENS_HEIGHT, U, V, decode


MODES = ("baseline", "shared-depth", "range-led", "depth-height", "rgb-patch", "cascade", "adaptive-patch",
         "depth-triggered-patch", "native-patch", "frame-depth", "lean-combined", "lean-rules",
         "lidar-band", "lidar-band-rules", "lidar-band-fixed", "lidar-width-rules", "lean-rules-slow-floor",
         "lean-rules-lidar", "lean-rules-fast-floor", "lean-rules-crop", "lean-rules-fast", "lean-rules-nofoot",
         "lean-rules-nofoot-early", "lean-rules-nofoot-sweep", "lean-rules-nofoot-sweep-fast",
         "lean-rules-nofoot-sweep-native", "lean-rules-nofoot-sweep-native-refined",
         "lean-rules-nofoot-sweep-native-geometry", "lean-rules-nofoot-sweep-native-fast-colour")

NATIVE_POLICIES = MODES[-4:]


class DepthFrame:
    """Build the camera-space point and floor maps once for each depth packet."""

    def __init__(self, codes, floor, pose, side, island, *, shared_faces=False, fast_width=False, fast_masks=False,
                 native_kernels=None, compact=False):
        pitch, roll = floor[:2]
        self.coefficients = pitch, roll
        self.compact = compact
        self.codes = np.ascontiguousarray(codes) if compact else codes
        codes = self.codes
        self.axial = decode(codes, axial=True)
        self.vertical = V-pitch-roll*U
        self.height = LENS_HEIGHT+self.axial*self.vertical
        self.valid = (codes > 0) & (codes < 255)
        self.fast_masks = fast_masks
        self.native_kernels = native_kernels
        self.ranged = np.where(self.valid, self.axial, 0.)
        points = np.where(self.valid & (self.height > 0))
        self.rows, self.columns = points
        self.sparse_forward = self.axial[points]
        self.sparse_lateral = self.sparse_forward*U[points]
        _, _, mount, yaw = depth_projection(pose, pose[0], side)
        self.origin = pose[0]+mount@rotation(pose[1])
        self.heading = pose[1]+yaw
        if not self.fast_masks:
            self.floor = self.valid & (abs(self.height) <= .009) & (V < pitch+roll*U)
            self.rays = np.column_stack((np.ones(100), U[0]))@rotation(self.heading)
            bounds = np.asarray(island)
            self.wall = rectangle_entries(self.origin, self.rays, bounds[:2], bounds[2:])
        self.shared_faces = shared_faces
        self.fast_width = fast_width
        self.faces = None
        self.lower = self.valid & (self.height >= .008) & (self.height <= .052)
        self.lower_points = self.lower[points] if fast_masks else None

    def lower_face(self, candidates, expected_range):
        """Use a frame component when one compact face explains the local returns."""
        if not self.shared_faces:
            return None
        if self.faces is None:
            self.faces = []
            _, labels, stats, _ = cv2.connectedComponentsWithStats(self.lower.astype(np.uint8), connectivity=8)
            for index, (x, y, width, height, points) in enumerate(stats[1:], 1):
                if width < 2 or height < 2 or points < 5 or points < .5*width*height:
                    continue
                window = np.s_[y:y+height, x:x+width]
                mask = labels[window] == index
                ranges = self.ranged[window][mask]
                if np.ptp(ranges) > .060:
                    continue
                distance = float(np.median(ranges))
                size = width*distance/FX
                if not .015 <= size <= .105:
                    continue
                flanks = np.r_[max(0, x-2):x, x+width:min(100, x+width+2)]
                backdrop = self.ranged[y:y+height, flanks]
                contrast = np.mean((backdrop <= 0.) | (backdrop >= distance+.09)) if backdrop.size else 0.
                quality = min(1., points/14)*.47+.25*points/(width*height)+.20*contrast-2.4*abs(size-.050)
                self.faces.append((window, mask, points, distance, quality))
        count = np.count_nonzero(self.lower & candidates)
        for window, mask, points, distance, quality in self.faces:
            score = quality-.70*abs(distance-expected_range)
            if points >= .75*count and score >= .48 and np.all(candidates[window][mask]):
                seed = np.zeros_like(candidates)
                seed[window] = mask
                return score, distance, window[1], seed
        return None

    def masks(self, forward, lateral):
        if self.fast_masks:
            dx, dy = self.sparse_forward-forward, self.sparse_lateral-lateral
            square = dx*dx+dy*dy
            inside = square <= .25**2
            # Keep the original hypot comparison at floating-point boundaries.
            boundary = abs(square-.25**2) <= 2e-16
            inside[boundary] = np.hypot(dx[boundary],dy[boundary]) <= .25
            if np.count_nonzero(inside) < 6 or np.count_nonzero(inside & self.lower_points) < 5:
                return None
            above = np.zeros_like(self.valid)
            above[self.rows[inside], self.columns[inside]] = True
            return above, None
        distance = np.hypot(self.sparse_forward-forward, self.sparse_lateral-lateral)
        inside = distance <= .25
        if np.count_nonzero(inside) < 6:
            return None
        above = np.zeros_like(self.valid)
        near = np.zeros_like(self.valid)
        closer = distance <= .20
        above[self.rows[inside], self.columns[inside]] = True
        near[self.rows[closer], self.columns[closer]] = True
        return above, near

    def raised_position_support(self, forward, lateral):
        """Check that an unclassified depth position has support above the horizon strip."""
        near = ((abs(self.sparse_forward-forward) <= .075) &
                (abs(self.sparse_lateral-lateral) <= .058))
        heights = self.height[self.rows[near], self.columns[near]]
        raised = (.023 <= heights) & (heights <= .115)
        if np.count_nonzero(raised) < 3:
            return False
        rows = self.rows[near][raised]
        columns = self.columns[near][raised]
        return bool(np.ptp(rows) >= 1 and np.ptp(columns) >= 1)


PATCH_HEIGHTS = np.linspace(.012, .043, 7)
UPPER_PATCH_HEIGHTS = np.linspace(.043, .079, 7)
PATCH_OFFSETS = np.r_[np.linspace(-.017, .017, 7), [-.060, -.046, .046, .060]]
SWEEP_OFFSETS = np.linspace(-.120, .120, 49)


def stripe_colour(sampled, valid):
    strengths = (colour_scores(sampled)[:,:,0],green_sign_strength(sampled)[0])
    candidates = []
    for colour, field, cutoff in zip(('red','green'),strengths,(.15,.105)):
        supported = np.flatnonzero(((field >= cutoff)&valid).sum(axis=0) >= 4)
        for columns in np.split(supported,np.flatnonzero(np.diff(supported)>1)+1):
            if not 5 <= len(columns) <= 17:
                continue
            lo, hi = int(columns[0]), int(columns[-1])+1
            shift = abs(float((SWEEP_OFFSETS[lo]+SWEEP_OFFSETS[hi-1])*.5))
            if shift > .055 or lo < 5 or hi+5 > len(SWEEP_OFFSETS):
                continue
            left, right = slice(lo-5,lo-1),slice(hi+1,hi+5)
            if min(valid[:,left].mean(),valid[:,right].mean()) < .60:
                continue
            face = field[:,lo:hi][valid[:,lo:hi]]
            flank = max(np.median(field[:,left][valid[:,left]]),np.median(field[:,right][valid[:,right]]))
            margin = float(np.median(face)-max(0.,flank))
            if margin >= .09:
                candidates.append((margin-shift,colour))
    candidates.sort(reverse=True)
    if candidates and (len(candidates)==1 or candidates[0][0]-candidates[1][0] >= .06):
        return candidates[0][1]
    return None


def coherent_green_stripe(sampled, valid):
    """Find one sign-width green patch against both local flanks."""
    red, green, blue = np.moveaxis(sampled.astype(np.float32), -1, 0)
    strength = (green-.5*(red+blue))/np.maximum(65., np.maximum(green, blue))
    coloured = ((green >= 36) & (green-red >= 14) & (blue-green <= 12)
                & (strength >= .13) & valid)
    columns = np.flatnonzero(coloured.sum(axis=0) >= 4)
    matches = 0
    for span in np.split(columns, np.flatnonzero(np.diff(columns)>1)+1):
        if not 6 <= len(span) <= 16:
            continue
        first, last = int(span[0]), int(span[-1])+1
        centre = (SWEEP_OFFSETS[first]+SWEEP_OFFSETS[last-1])*.5
        if abs(centre) > .045 or first < 5 or last+5 > len(SWEEP_OFFSETS):
            continue
        body = coloured[:, first:last]
        left, right = slice(first-5, first-1), slice(last+1, last+5)
        if body.mean() < .70 or min(valid[:, left].mean(), valid[:, right].mean()) < .75:
            continue
        background = np.r_[strength[:, left][valid[:, left]], strength[:, right][valid[:, right]]]
        if np.median(strength[:, first:last][body])-max(0., np.quantile(background, .8)) >= .16:
            matches += 1
    return 'green' if matches == 1 else None


def ray_box(camera, direction, bounds):
    entry, exit_ = -math.inf, math.inf
    for coordinate, delta, lo, hi in zip(camera, direction, bounds[:2], bounds[2:]):
        if abs(delta) < 1e-10:
            if not lo <= coordinate <= hi:
                return math.inf, math.inf
            continue
        a, b = (lo-coordinate)/delta, (hi-coordinate)/delta
        entry, exit_ = max(entry, min(a,b)), min(exit_, max(a,b))
    if exit_ <= max(0., entry):
        return math.inf, math.inf
    return max(0., entry), exit_


def sample_colour_patch(run, pose, index, goal, *, native=False, sweep=False, fast=False, heights=None,
                        minimum_range_m=.55, check_width_occlusion=False):
    """Project and sample the patch once for the requested height band."""
    xy, heading = pose
    turn = rotation(heading)
    camera = xy+np.array([.0975+run.lens["parameters"][7], 0.])@turn
    centre = (goal-camera)@turn.T
    distance = np.linalg.norm(centre)
    if not minimum_range_m <= distance <= 2.15:
        return None
    direction = centre/distance
    if fast:
        ray = direction@turn
        face = distance-.025/max(abs(ray[0]),abs(ray[1]))
        x0, y0, x1, y1 = run.island
        wall, _ = ray_box(camera, ray, (x0-.01,y0-.01,x1+.01,y1+.01))
        _, outer = ray_box(camera, ray, (0.,0.,run.field_size,run.field_size))
    else:
        face = near_face(direction[None, :], centre, -heading)[0]
        bounds = np.asarray(run.island)
        ray = (direction@turn)[None, :]
        inner, _ = box_distances(camera, ray, bounds[:2]-.010, bounds[2:]+.010)
        _, perimeter = box_distances(camera, ray, np.zeros(2), np.full(2,run.field_size))
        wall, outer = inner[0], perimeter[0]
    if min(wall,outer) < face+.015:
        return None
    across = np.array([-direction[1],direction[0]])
    offsets = SWEEP_OFFSETS if sweep else PATCH_OFFSETS
    ground = face*direction+offsets[:,None]*across
    pixels = projected_columns(ground, PATCH_HEIGHTS if heights is None else heights, run.lens)
    if fast:
        sampled, valid = run.rgb_grid(index).sample(pixels, run.lens["image_support"])
        if check_width_occlusion:
            ranges = np.linalg.norm(ground, axis=1)
            rays = ground @ turn / ranges[:, None]
            margin = .010
            bounds = np.asarray(run.island)
            inner, _ = box_distances(camera, rays, bounds[:2]-margin, bounds[2:]+margin)
            _, edge = box_distances(camera, rays, np.zeros(2), np.full(2,run.field_size))
            valid &= (np.minimum(inner, edge) >= ranges+.015)[None, :]
        return sampled, valid
    elif native:
        return sample_native_patch(*run.camera_payload(index), pixels, run.lens["image_support"])
    return sample_rgb(run.image(index)[0], pixels, run.lens["image_support"])


def patch_colour(run, pose, index, goal, *, native=False, sweep=False, fast=False, heights=None,
                 green_stripe=False):
    """Read the lower portion common to all three heights at a supported slot."""
    patch = sample_colour_patch(run, pose, index, goal, native=native, sweep=sweep, fast=fast, heights=heights)
    if patch is None:
        return None
    return classify_colour_patch(*patch, sweep=sweep, green_stripe=green_stripe)


def classify_colour_patch(sampled, valid, *, sweep=False, green_stripe=False):
    if sweep:
        return coherent_green_stripe(sampled, valid) if green_stripe else stripe_colour(sampled, valid)
    if valid[:, :7].mean() < .85 or valid[:, 7:].mean() < .65:
        return None
    colours = colour_scores(sampled)
    red = colours[:, :, 0]
    green, _ = green_sign_strength(sampled)
    votes = []
    for name, strength, cutoff, contrast in (("red", red, .17, .12), ("green", green, .115, .09)):
        flank = strength[:, 7:][valid[:, 7:]]
        level = max(cutoff, float(np.quantile(flank, .8))+contrast)
        body = (strength[:, :7] >= level) & valid[:, :7]
        if body.mean() >= .70 and np.sum(body.mean(axis=0) >= .71) >= 5:
            votes.append(name)
    return votes[0] if len(votes) == 1 else None


class ReplayPolicy:
    def __init__(self, mode, *, two_depth_votes=False, standard_clearance=False, range_colour=False,
                 deadline_evidence=False, history_colour=False, lidar_association=False, earlier_range_evidence=False,
                 far_background_prompt=False, paired_short=False, range_height_consensus=False,
                 depth_pose_recheck=False, corroborated_depth_timing=False):
        if mode not in MODES:
            raise ValueError(f"Unknown replay policy {mode}")
        self.mode = mode
        self.two_depth_votes = two_depth_votes
        self.standard_clearance = standard_clearance
        self.range_colour = range_colour
        self.deadline_evidence = deadline_evidence
        self.history_colour = history_colour
        self.lidar_association = lidar_association
        self.earlier_range_evidence = earlier_range_evidence
        self.far_background_prompt = far_background_prompt
        self.paired_short = paired_short
        self.range_height_consensus = range_height_consensus
        self.depth_pose_recheck = depth_pose_recheck
        self.corroborated_depth_timing = corroborated_depth_timing
        self.metrics = Counter()
        self.band = mode.startswith("lidar-band")
        self.width_only = mode == "lidar-width-rules"
        self.native = mode.startswith('lean-') or mode == "native-patch" or self.band or self.width_only
        self.frame_depth = mode.startswith('lean-') or mode in ("frame-depth", "lidar-width-rules")
        self.use_rules = mode.endswith("-rules") or mode.startswith("lean-rules-") or mode == "lidar-band-fixed"
        self.sweep = mode.startswith('lean-rules-nofoot-sweep')
        self.rgb_fast = mode.endswith('-native-fast-colour')
        if history_colour and not (self.rgb_fast and deadline_evidence):
            raise ValueError('The RGB history trial requires the native deadline-evidence policy')
        if earlier_range_evidence and not (history_colour and lidar_association and standard_clearance and range_colour):
            raise ValueError('Earlier range evidence requires native RGB history and accepted LiDAR association')
        if far_background_prompt and not earlier_range_evidence:
            raise ValueError('The far-background cue requires the earlier range evidence profile')
        if paired_short and not (earlier_range_evidence and two_depth_votes):
            raise ValueError('Paired short signs require the earlier range evidence and depth vote profile')
        if range_height_consensus and not earlier_range_evidence:
            raise ValueError('Range height consensus requires the earlier range evidence profile')
        if depth_pose_recheck and not (paired_short and range_height_consensus):
            raise ValueError('Depth pose rechecks require the corroborated short and tall height policies')
        if corroborated_depth_timing and not depth_pose_recheck:
            raise ValueError('Corroborated depth timing requires depth pose rechecks')
        self.compact = mode.endswith('-native-geometry') or self.rgb_fast
        self.refined = mode.endswith('-native-refined') or self.compact
        use_native = mode in NATIVE_POLICIES
        self.fast_masks = mode.endswith('-sweep-fast') or use_native
        self.native_kernels = library() if use_native else None
        if use_native and self.native_kernels is None:
            raise ValueError('The native sweep policy requires its compiled library')
        if self.compact and not hasattr(self.native_kernels, "depth_face_bands"):
            raise ValueError('The geometry policy requires the depth band kernel')
        self.early_band_position = mode == 'lean-rules-nofoot-early' or self.sweep
        self.lidar_shortlist = mode in ("lean-rules-lidar", "lean-rules-fast") or self.early_band_position
        self.fast_floor = mode in ("lean-rules-fast-floor", "lean-rules-fast") or self.early_band_position
        self.cropped_rgb = mode in ("lean-rules-crop", "lean-rules-fast") or self.early_band_position
        self.no_footprint = mode.startswith("lean-rules-nofoot")
        self.fast_width = mode == "lean-rules-fast" or self.no_footprint
        slow_floor = self.band or self.width_only or mode == "lean-rules-slow-floor"
        self.band_floor = BandFloor(fixed=mode == "lidar-band-fixed") if slow_floor else None

    def gate_pruning(self, targets):
        return GatePruning(targets) if self.use_rules else None

    def floor(self, run, side, index, now):
        if self.band_floor:
            return self.band_floor.sample(run, side, index, now, self.metrics)
        if self.refined:
            return run.cluster_floor(side, index, fast=True, native=True)
        return run.cluster_floor(side, index, fast=True) if self.fast_floor else run.cluster_floor(side, index)

    def prepare_depth(self, run, codes, floor, pose, side):
        if self.band:
            return WidthBandFrame(codes, floor, pose, side, run.island)
        if self.mode != "baseline":
            return DepthFrame(codes, floor, pose, side, run.island, shared_faces=self.frame_depth,
                              fast_width=self.fast_width, fast_masks=self.fast_masks, native_kernels=self.native_kernels,
                              compact=self.compact)
        return None

    def rgb(self, run, pose, features, index, target, track, now, read_full):
        if self.mode in ("baseline", "shared-depth"):
            self.metrics["full_rgb_checks"] += 1
            return read_full(features, index, target)
        if not track.exact_site:
            self.metrics["rgb_before_exact_slot_skipped"] += 1
            return None, None
        contested = False
        depth_triggered = self.mode == "depth-triggered-patch" or self.native or self.frame_depth
        adaptive = self.mode == "adaptive-patch" or depth_triggered
        if adaptive:
            contested = (any(now-stamp < .35 and label != track.colour for stamp, label in track.colour_votes)
                         or any(now-stamp < .20 and label != track.height for stamp, label, _ in track.depth_height))
        if track.colour and track.height and now-track.last_rgb_sample < .24 and not contested:
            self.metrics["rgb_after_confirmation_skipped"] += 1
            return None, None
        track.last_rgb_sample = now
        if self.mode in ("range-led", "depth-height"):
            self.metrics["full_rgb_checks"] += 1
            colour, height = read_full(features, index, target)
            return colour, None if self.mode == "depth-height" else height
        self.metrics["rgb_patch_checks"] += 1
        sweep = self.sweep and not track.colour
        patch = sample_colour_patch(run, pose, index, track.goal, native=self.native, sweep=sweep, fast=self.rgb_fast)
        colour = classify_colour_patch(*patch, sweep=sweep) if patch is not None else None
        if colour:
            self.metrics["rgb_patch_hits"] += 1
        if self.band or self.width_only:
            if not colour and not track.colour and now-track.last_rgb_full >= .12:
                self.metrics['rgb_floor_colour_checks'] += 1
                track.last_rgb_full = now
                colour = lower_rgb_colour(run, index, pose, track.goal)
            return colour, None
        # Preserve periodic full views for height confirmation and uncertainty.
        audit_due = adaptive and now-track.last_rgb_full >= .65
        height_voting = (depth_triggered and track.height is None
                         and any(now-stamp < .20 for stamp, _, _ in track.depth_height))
        interval = 0. if height_voting else .165
        height = None
        if (not colour or track.height is None or contested or audit_due) and now-track.last_rgb_full >= interval:
            self.metrics["full_rgb_checks"] += 1
            track.last_rgb_full = now
            detailed, height = read_full(features, index, target)
            if colour and detailed and colour != detailed:
                return None, None
            colour = detailed or colour
        if self.range_colour and not colour and not track.colour and track.lidar_seen and self.rgb_fast:
            xy, heading = pose
            dx, dy = track.goal-xy
            # Prefer the sector the front sensors can cross-check. A rear view
            # can contain another sign on almost the same bearing.
            if dx*math.cos(heading)+dy*math.sin(heading) >= .26*math.hypot(dx, dy):
                self.metrics['upper_patch_checks'] += 1
                colour = patch_colour(run, pose, index, track.goal, native=True, sweep=True, fast=True,
                                      heights=UPPER_PATCH_HEIGHTS)
                if colour:
                    self.metrics['upper_patch_hits'] += 1
        if (self.deadline_evidence and self.rgb_fast and not colour and not track.colour
                and track.height == 50 and track.exact_site
                and not any(label != 50 and now-stamp <= .22 for stamp, label, _ in track.depth_height)):
            colour = self.short_green_patch(patch, 'exact')
        return colour, height

    def short_colour(self, track, sites, now, event):
        """Reuse agreeing RGB observations once a short sign has a well supported slot."""
        if not track.exact_site or track.lidar_seen or track.height != 50 or track.colour:
            return
        if event['height_votes'] < 3 or not track.early_colour_votes:
            return
        votes = [(stamp, colour) for stamp, colour in track.early_colour_votes if now-stamp <= .28]
        if len(votes) < 2 or len({colour for _, colour in votes}) != 1:
            return
        if any(now-stamp <= .28 and colour != votes[-1][1] for stamp, colour in track.colour_votes):
            return
        position = np.asarray(track.position)
        own = math.hypot(*(position-track.goal))
        other = sites[np.any(sites != track.goal, axis=1)]
        lead = np.linalg.norm(other-position, axis=1).min()-own if len(other) else math.inf
        span = votes[-1][0]-votes[0][0]
        if len(votes) >= 3 and span >= .085:
            qualified = lead >= .035
            if not qualified and self.earlier_range_evidence and event['height_votes'] >= 4:
                qualified = self.corroborating_short_ranges(track, other, now)
        elif len(votes) == 2 and span >= .045 and lead >= .080 and own <= .10 and event['height_votes'] >= 5:
            recent = [label for stamp, label, _ in track.depth_height if now-stamp <= .28]
            exact = [point for stamp, point, same_slot in track.ranges if same_slot and now-stamp <= .20]
            qualified = (len(recent) >= 5 and all(label == 50 for label in recent) and len(exact) >= 2
                         and math.dist(exact[-1], exact[-2]) <= .060)
        else:
            qualified = False
        if qualified:
            track.colour = event['colour'] = votes[-1][1]
            track.early_colour_votes.clear()
            self.metrics['rgb_provisional_confirmations'] += 1

    def corroborating_short_ranges(self, track, other, now):
        """Allow a recent exact return to resolve a centroid near a slot boundary."""
        if track.lidar_hits() or any(label != 50 and now-stamp <= .22 for stamp, label, _ in track.depth_height):
            return False
        colour_stamps = [stamp for stamp, _ in track.early_colour_votes if now-stamp <= .22]
        if len(colour_stamps) < 3 or colour_stamps[-1]-colour_stamps[0] < .085:
            return False
        valid = {stamp for stamp, label, strong in track.depth_height if strong and now-stamp <= .15}
        points = [point for stamp, point, exact in track.ranges if exact and stamp in valid]
        if len(points) < 2 or math.dist(*points[-2:]) > .035:
            return False
        earlier, latest = points[-2:]
        prior_error, latest_error = (math.dist(point, track.goal) for point in (earlier, latest))
        if latest_error > .090:
            return False
        prior_lead = min((math.dist(earlier, site) for site in other), default=math.inf) - prior_error
        latest_lead = min((math.dist(latest, site) for site in other), default=math.inf) - latest_error
        if prior_lead >= .015 and latest_lead >= .035:
            self.metrics['latest_range_corroborations'] += 1
            return True
        return False

    def early_colour(self, run, pose, index, track, now):
        """Sample a short sign supported by depth while its exact slot is still pending."""
        if not self.refined or len(track.lidar_hits()) >= 2:
            return
        normal_height = track.height == 50 or (self.two_depth_votes and track.height is None)
        colour = None
        sampled = (normal_height and track.position is not None
                   and sum(label == 50 and now-stamp <= .28 for stamp, label, _ in track.depth_height) >= 2)
        patch = None
        if sampled:
            self.metrics["rgb_provisional_checks"] += 1
            patch = sample_colour_patch(run, pose, index, track.goal, native=True, sweep=True, fast=self.rgb_fast)
            colour = classify_colour_patch(*patch, sweep=True) if patch is not None else None
        if not colour and self.deadline_evidence and self.rgb_fast and not track.lidar_seen:
            if track.ranges and track.depth_height:
                stamp, _, exact = track.ranges[-1]
                depth_stamp, label, strong = track.depth_height[-1]
                if exact and stamp == depth_stamp and label == 50 and strong and now-stamp <= .105:
                    if not sampled:
                        patch = sample_colour_patch(run, pose, index, track.goal, native=True, sweep=True, fast=True)
                    colour = self.short_green_patch(patch, 'early')
        if colour:
            track.early_colour_votes.append((now, colour))

    def short_green_patch(self, patch, phase):
        self.metrics[f'short_coherent_green_{phase}_checks'] += 1
        colour = classify_colour_patch(*patch, sweep=True, green_stripe=True) if patch is not None else None
        self.metrics[f'short_coherent_green_{phase}_hits'] += int(bool(colour))
        return colour

    def note_depth_prompt(self, track, width, now, side):
        """Two coherent lower-face returns can prompt RGB before the slot is exact."""
        if (track.short_history_checked or track.depth_prompt_checked or track.colour
                or track.lidar_seen or len(track.lidar_hits()) >= 2):
            return
        offset = width.get('offset_mm')
        if (offset is None or math.hypot(*offset) > 155 or width.get('height_class') not in (None,'short')
                or width.get('points',0) < 10 or width.get('clearing_columns',0) < 3 or width.get('score',0) < .50):
            return
        previous = track.previous_depth_prompt
        track.previous_depth_prompt = now, side, offset
        if (previous is not None and .025 <= now-previous[0] <= .13
                and side == previous[1] and math.dist(previous[2],offset) <= 55):
            track.depth_prompt_s = now

    def revisit_short_images(self, run, features, target, track, observation, now, history, read_full):
        """Revisit a few admitted RGB frames while retaining their original observation times."""
        if (track.short_history_checked or track.colour or track.lidar_seen or
                len(track.lidar_hits()) >= 2 or not history):
            return
        strong = (track.far_background_prompt_s == now or
                  (observation is not None and observation[1] and observation[2] == 50 and observation[3]
                   and math.dist(observation[0], track.goal) <= .085))
        if not strong and track.depth_prompt_s != now:
            return
        camera = run.camera
        available = [(stamp,index,pose) for stamp,index,pose in reversed(history)
                     if .025 <= now-stamp <= .27 and (not isinstance(camera, dict) or index in camera)]
        if not available:
            return
        if strong:
            track.short_history_checked = True
        else:
            track.depth_prompt_checked = True
        previous = {stamp for votes in (track.early_colour_votes, track.colour_votes, track.rgb_height)
                    for stamp, _ in votes}
        colours, heights = {}, {}
        detailed = 0
        for stamp, index, pose in available[:3]:
            if stamp in previous:
                continue
            xy, heading = pose
            dx, dy = track.goal-xy
            if dx*math.cos(heading)+dy*math.sin(heading) < .35*math.hypot(dx,dy):
                continue
            self.metrics['short_history_stripes'] += 1
            patch = sample_colour_patch(run, pose, index, track.goal, native=True, sweep=True, fast=True)
            if patch is None:
                continue
            colour = classify_colour_patch(*patch, sweep=True)
            if not colour:
                colour = classify_colour_patch(*patch, sweep=True, green_stripe=True)
            if not colour:
                continue
            if detailed < 2:
                detailed += 1
                self.metrics['short_history_detailed'] += 1
                confirmed, label = read_full(features, index, target)
                if confirmed and confirmed != colour:
                    continue
                if confirmed == colour and label == 50:
                    heights[stamp] = label
            colours[stamp] = colour
        self.metrics['short_history_colours'] += len(colours)
        self.metrics['short_history_heights'] += len(heights)
        if colours:
            track.early_colour_votes.extend(colours.items())
            track.early_colour_votes = deque(sorted(track.early_colour_votes))
        if heights:
            track.rgb_height.extend(heights.items())
            track.rgb_height = deque(sorted(track.rgb_height))

    def contrast_sufficient(self, width):
        if self.mode != "cascade" or not width.get("height_class"):
            return False
        if (width["points"] < 14 or width["score"] < .47 or math.hypot(*width["offset_mm"]) > 65
                or width["columns"] < 3):
            return False
        if width["height_class"] == "tall":
            return width["coverage"] >= .37 and width["upper_separation"] >= .65
        return width["clearing_columns"] >= 3 and width["measured_clearing_columns"] >= 1

    def skip_settled_fit(self, width, track, side, now):
        if not self.frame_depth or not (track.exact_site and track.colour and track.height):
            return False
        height = {"short": 50, "standard": 100, "tall": 150}.get(width.get("height_class"))
        if height not in (None, track.height) or now-track.last_depth_fits.get(side, -math.inf) >= .125:
            track.last_depth_fits[side] = now
            return False
        return True
