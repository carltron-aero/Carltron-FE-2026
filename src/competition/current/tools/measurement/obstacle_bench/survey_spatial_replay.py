"""Replay free-space obstacle proposals from raw, registered LiDAR and ToF."""

import argparse
from collections import Counter
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import tarfile

import numpy as np

from score_survey_frames import (clock_offset, cv2, depth_at, load_lidar, pose_at,
                                rays_at, read_depth, read_pose)
from survey_perception_models import LENS_HEIGHT, U, V, decode, dynamic_floor, rotation


CELL = .0125
HALF_SIGN = .025


@dataclass
class Proposal:
    at: float
    source: str
    origin: np.ndarray
    points: np.ndarray
    surface: np.ndarray
    centre: np.ndarray
    top_mm: float | None


@dataclass
class Track:
    centre: np.ndarray
    observations: list[Proposal] = field(default_factory=list)

    def add(self, proposal):
        self.observations.append(proposal)
        self.centre = np.median([p.centre for p in self.observations[-24:]], axis=0)


def open_course(points, field_size, island, margin):
    x, y = points[:, :2].T
    x0, y0, x1, y1 = island
    inside = (x >= margin) & (x <= field_size - margin) & (y >= margin) & (y <= field_size - margin)
    near_island = ((x >= x0-margin) & (x <= x1+margin) & (y >= y0-margin) & (y <= y1+margin))
    return points[inside & ~near_island]


def proposals(points, origin, at, source, field_size, island):
    """Extract compact return clusters before consulting any sign positions."""
    points = open_course(points, field_size, island, .090)
    lidar = source == "lidar"
    minimum = 2 if lidar else 8
    if len(points) < minimum:
        return []
    extent = math.ceil(field_size / CELL) + 1
    raster = np.zeros((extent, extent), dtype=np.uint8)
    x, y = np.floor(points[:, :2] / CELL).astype(int).T
    raster[y, x] = 1
    _, labels = cv2.connectedComponents(cv2.dilate(raster, np.ones((3, 3), dtype=np.uint8)))
    output = []
    assigned = labels[y, x]
    for label, n in enumerate(np.bincount(assigned)):
        if label == 0 or n < minimum:
            continue
        cluster = points[assigned == label]
        if max(np.ptp(cluster[:, :2], axis=0)) > (.15 if lidar else .17):
            continue
        top = None
        if not lidar:
            if np.ptp(cluster[:, 2]) < .017:
                continue
            top = float(1000 * np.quantile(cluster[:, 2], .90))
        surface = np.median(cluster[:, :2], axis=0)
        direction = surface - origin
        axis = np.argmax(abs(direction))
        centre = surface.copy()
        centre[axis] += HALF_SIGN * np.sign(direction[axis])
        selected = np.linspace(0, len(cluster)-1, min(24, len(cluster)), dtype=int)
        output.append(Proposal(at, source, origin, cluster[selected, :2], surface, centre, top))
    return output


def depth_cloud(frame, pose, side, calibration, axial=True):
    turn, nominal = calibration
    floor = dynamic_floor(frame, turn, nominal) or nominal
    pitch, roll = floor["coefficients"][:2]
    xy, yaw = pose
    handedness = 1 if side == "left" else -1
    origin = xy + np.array([.1741, handedness * .02275]) @ rotation(yaw)
    direction = yaw + math.radians(handedness * 29)
    codes = np.rot90(frame[0], turn)
    distance = decode(codes, axial=axial)
    elevation = LENS_HEIGHT + distance * (V - pitch - roll * U)
    valid = ((codes > 0) & (codes < 255) & (distance >= .18) & (distance <= 1.60)
             & (elevation >= .013) & (elevation <= .205))
    d = distance[valid]
    horizontal = origin + np.column_stack((d, d * U[valid])) @ rotation(direction)
    return origin, np.column_stack((horizontal, elevation[valid]))


def read_proposals(folder, calibration, course, *, axial=True):
    # Archives come from the survey verifier on drive F.
    offset, _ = clock_offset(json.loads((folder/"clock-exchanges.json").read_bytes()))
    poses = read_pose(folder, offset, .125)
    _, index = np.unique(poses[:, 0], return_index=True)
    poses = poses[index]
    domain = course["field_size"], course["inner_island"]
    selected = Counter()
    events = []
    with tarfile.open(folder/"robot.tar") as archive:
        members = {m.name.removeprefix("./"): m for m in archive if m.isfile()}
        ranges = load_lidar(archive, members)
        for t in ranges[0][::3]:
            scan = rays_at(ranges, poses, t)
            if scan is None:
                continue
            (origins, directions, distance), _, available = scan
            useful = (distance >= .17) & (distance <= 1.75)
            cloud = origins[useful] + directions[useful] * distance[useful, None]
            events.extend(proposals(cloud, np.median(origins, axis=0), available, "lidar", *domain))
            selected["lidar"] += 1
        for side, sensor in calibration.items():
            stream = read_depth(archive, members, side)
            for stamp in stream[0][::4]:
                pose = pose_at(poses, stamp)
                if pose is None:
                    continue
                frame = depth_at(stream, stamp)
                origin, cloud = depth_cloud(frame[0], pose, side, sensor, axial=axial)
                events.extend(proposals(cloud, origin, stamp, side, *domain))
                selected[side] += 1
            stream[2].close()
    return sorted(events, key=lambda p: p.at), dict(selected)


def track_proposals(proposals_list):
    tracks = []
    for event in proposals_list:
        nearest = min(tracks, key=lambda t: np.linalg.norm(event.centre-t.centre), default=None)
        if nearest is None or np.linalg.norm(event.centre-nearest.centre) > .11:
            nearest = Track(event.centre)
            tracks.append(nearest)
        nearest.add(event)
    return tracks


def square_centre(observations):
    """Fit the first visible intersection of a 50 mm footprint to the return rays."""
    origin = np.concatenate([np.broadcast_to(o.origin, o.points.shape) for o in observations])
    end = np.concatenate([o.points for o in observations])
    delta = end - origin
    distance = np.linalg.norm(delta, axis=1)
    directions = delta / distance[:, None]
    weights = np.concatenate([np.full(len(o.points), (1.5 if o.source == "lidar" else 1.) / len(o.points))
                              for o in observations])
    start = np.median([o.centre for o in observations], axis=0)
    steps = np.linspace(-.043, .043, 15)
    candidates = start + np.column_stack((np.repeat(steps, len(steps)), np.tile(steps, len(steps))))
    relative = candidates[:, None, :] - origin[None, :, :]
    side = abs(directions) < 1e-9
    with np.errstate(divide="ignore", invalid="ignore"):
        a = (relative - HALF_SIGN) / directions
        b = (relative + HALF_SIGN) / directions
    lo = np.where(side, -np.inf, np.minimum(a, b)).max(axis=2)
    hi = np.where(side, np.inf, np.maximum(a, b)).min(axis=2)
    valid = (hi > lo) & (lo > 0) & ~((abs(relative) > HALF_SIGN) & side).any(axis=2)
    loss = np.where(valid, np.minimum(abs(lo - distance), .065), .065)
    best = np.argmin(loss @ weights / weights.sum() + .12 * np.linalg.norm(candidates-start, axis=1))
    return candidates[best]


def maps(events, minimum_frames):
    output = {}
    for method, sensors in (("lidar_only", {"lidar"}), ("tof_only", {"left", "right"}),
                            ("pool", {"lidar", "left", "right"})):
        tracks = track_proposals([r for r in events if r.source in sensors])
        detections = []
        for track in tracks:
            observations = track.observations
            identity = {(r.source, r.at) for r in observations}
            timestamps = sorted({r.at for r in observations})
            if len(identity) < minimum_frames or timestamps[-1] - timestamps[0] < .45:
                continue
            top_mm = [r.top_mm for r in observations if r.top_mm is not None]
            detections.append(dict(surface_m=np.median([r.surface for r in observations], axis=0).tolist(),
                                   face_offset_m=np.median([r.centre for r in observations], axis=0).tolist(),
                                   square_fit_m=square_centre(observations).tolist(),
                                   frames=dict(Counter(source for source, _ in identity)),
                                   top_mm=round(float(np.median(top_mm)), 2) if top_mm else None,
                                   depth_samples=len(top_mm), first_s=timestamps[0], last_s=timestamps[-1]))
        output[method] = sorted(detections, key=lambda d: d["first_s"])
    return output


def score_map(detections, layout, estimator, max_error_m=.105):
    available = set(layout)
    assigned = {}
    false = []
    for detection in sorted(detections, key=lambda d: -sum(d["frames"].values())):
        position = detection[estimator]
        match = min(available, key=lambda name: math.dist(position, layout[name][:2]), default=None)
        if match is not None and (error := math.dist(position, layout[match][:2])) <= max_error_m:
            assigned[match] = dict(error_mm=round(1000 * error, 2), **detection)
            available.remove(match)
        else:
            false.append(detection)
    errors = [a["error_mm"] for a in assigned.values()]
    return dict(found=len(assigned), missing=sorted(available), unmatched=false,
                median_error_mm=float(np.median(errors)) if errors else None, matches=assigned)


def replay(folder, calibration, course, *, axial=True):
    events, selected = read_proposals(folder, calibration, course, axial=axial)
    output = maps(events, minimum_frames=5)
    return dict(depth_range="axial" if axial else "radial", sensor_samples=selected,
                proposals=dict(Counter(event.source for event in events)),
                maps=output, scoring={method: {estimator: score_map(detections, course["layout"], estimator)
                                               for estimator in ("surface_m", "face_offset_m", "square_fit_m")}
                                      for method, detections in output.items()})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archives", nargs="+", type=Path)
    parser.add_argument("--calibration", required=True, type=Path)
    parser.add_argument("--course", required=True, type=Path)
    parser.add_argument("--depth-range", choices=("axial", "radial"), default="axial")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    calibration = json.loads(args.calibration.read_bytes())["floors"]
    course = json.loads(args.course.read_bytes())
    result = {}
    for archive in args.archives:
        result[archive.name] = replay(archive, calibration, course, axial=args.depth_range == "axial")
        print(f"Replayed {archive.name}", flush=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
