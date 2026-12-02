"""Compare projected RGB shape tests on independently proposed obstacle locations."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import tarfile

import numpy as np

from score_survey_frames import (LENS, clock_offset, cv2, estimate, grounded_height, near_face,
                                pose_at, projected_columns, read_pose, read_records,
                                rgb_face, rgb_from_record, rotation, sample_colours)
from survey_spatial_replay import open_course, score_map


HEIGHTS = np.arange(.005, .191, .005)
CLASSES = {50: "short", 100: "standard", 150: "tall"}
OFFSETS = np.array([[0., 0.], [-.028, 0.], [.028, 0.], [0., -.028], [0., .028],
                    [-.040, -.040], [-.040, .040], [.040, -.040], [.040, .040]])


def depth_count(row):
    return sum(n for source, n in row["frames"].items() if source != "lidar")


def compact_proposals(maps, course):
    """Keep fulfilled range tracks in the course interior, with no slot coordinates."""
    order = sorted(maps["pool"], key=lambda r: -(r["frames"].get("lidar", 0) + 2 * depth_count(r)))
    kept = []
    for row in order:
        lidar = row["frames"].get("lidar", 0)
        if lidar < 45 and depth_count(row) < 10:
            continue
        xy = row["square_fit_m"]
        if lidar >= 45:
            original = min(maps["lidar_only"], key=lambda d: math.dist(xy, d["square_fit_m"]))
            if original["frames"]["lidar"] >= 45 and math.dist(xy, original["square_fit_m"]) < .10:
                xy = original["square_fit_m"]
        if not len(open_course(np.array([xy]), course["field_size"], course["inner_island"], .14)):
            continue
        if any(math.dist(xy, d["proposed_m"]) < .14 for d in kept):
            continue
        kept.append(dict(row, proposed_m=xy))
    return kept


def shape_template(img, lens, centre, *, trace=None):
    """Score a low face, a filled silhouette, and a transition around each nominal top."""
    distance = np.linalg.norm(centre)
    if not .20 <= distance <= 1.72:
        return None
    radial = centre / distance
    across = np.array([-radial[1], radial[0]])
    width = np.r_[np.linspace(-.020, .020, 9), -.044, -.056, .044, .056]
    basis = centre - .025 * radial + width[:, None] * across
    pixels = projected_columns(basis, HEIGHTS, lens)
    values, valid = sample_colours(img, pixels, lens["image_support"])
    background = np.maximum(0., np.median(values[:, 9:], axis=1))
    contrast = values[:, :9] - background[:, None]
    supported = (contrast > .105) & valid[:, :9, None] & valid[:, 9:].all(axis=1)[:, None, None]
    above_floor = (HEIGHTS >= .010) & (HEIGHTS <= .033)
    lower_support = supported[above_floor].mean(axis=(0, 1))
    choices = []
    if trace is not None:
        trace.update(pixels=pixels, valid=valid, supported=supported, heights=HEIGHTS, tests=[])
    for height, label in CLASSES.items():
        top = height / 1000
        body = (HEIGHTS >= .012) & (HEIGHTS <= top - .008)
        upper_body = (HEIGHTS >= top - .023) & (HEIGHTS <= top - .006)
        above = (HEIGHTS >= top + .010) & (HEIGHTS <= top + .030)
        if valid[above, :9].mean() < .75:
            continue
        filled = supported[body].mean(axis=(0, 1))
        tip = supported[upper_body].mean(axis=(0, 1))
        beyond = supported[above].mean(axis=(0, 1))
        for i, colour in enumerate(("red", "green")):
            if trace is not None:
                trace["tests"].append(dict(height_mm=height, colour=colour, base=float(lower_support[i]),
                                           body=float(filled[i]), tip=float(tip[i]), above=float(beyond[i])))
            if lower_support[i] < .50 or filled[i] < .59 or tip[i] < .46 or beyond[i] > .28:
                continue
            score = .35 * filled[i] + .35 * (tip[i] - beyond[i]) + .30 * lower_support[i]
            choices.append((float(score), colour, label))
    choices.sort(reverse=True)
    if not choices or (len(choices) > 1 and choices[0][0] - choices[1][0] < .07):
        return None
    return choices[0]


def short_sign_edge(img, lens, centre, yaw, *, trace=None):
    """Test the 50 mm hypothesis from the face edge and the visible band above it."""
    distance = np.linalg.norm(centre)
    if not .18 <= distance <= 1.75:
        return {}
    heights = np.arange(0, .171, .0025)
    bearing = math.atan2(centre[1], centre[0])
    angles = bearing + np.arctan2(np.r_[np.linspace(-.016, .016, 9), -.048, -.060, .048, .060], distance)
    directions = np.column_stack((np.cos(angles), np.sin(angles)))
    ranges = near_face(directions[:9], centre, yaw)
    pixels = projected_columns(directions * np.r_[ranges, np.repeat(np.median(ranges), 4)][:, None], heights, lens)
    colours, valid = sample_colours(img, pixels, lens["image_support"])
    core = colours[:, :9]
    flank = np.maximum(0, np.median(colours[:, 9:], axis=1))
    contrast = core - flank[:, None]
    body = (heights >= .010) & (heights <= .035)
    edge = (heights >= .030) & (heights <= .070)
    gap = (heights >= .075) & (heights <= .105)
    upper = heights > .105
    if trace is not None:
        trace.update(pixels=pixels, valid=valid, bands=(body, gap, upper))
    # Check coverage through the taller hypotheses so a clipped image cannot
    # supply evidence that the sign ends early.
    if min(valid[band].mean() for band in (body, gap, upper)) < .85:
        return dict(status="insufficient_image")
    candidates = []
    for channel, colour in enumerate(("red", "green")):
        body_colour = np.median(core[body, :, channel], axis=0)
        body_contrast = np.median(contrast[body, :, channel], axis=0)
        supported = (body_colour >= .10) & (body_contrast >= .075)
        if supported.sum() < 5:
            continue
        colour_floor = np.maximum(.065, body_colour * .34)
        matches = (core[:, :, channel] >= colour_floor) & valid[:, :9]
        # Use absolute chroma here. A same-colour background makes the result
        # ambiguous, even when a dark band briefly interrupts the face.
        coherent = matches[:, supported].mean(axis=1) >= .55
        continuation = np.convolve(coherent.astype(int), np.ones(3, dtype=int), mode="same") >= 3
        gap_fraction = float(matches[gap][:, supported].mean())
        transitions = []
        for col in np.flatnonzero(supported):
            score = core[:, col, channel]
            level = (body_colour[col] + max(0., float(np.median(score[gap])))) * .5
            crossing = np.flatnonzero(edge[:-1] & (score[:-1] >= level) & (score[1:] < level))
            if len(crossing) != 1:
                continue
            i = crossing[0]
            fraction = (score[i] - level) / (score[i] - score[i+1])
            transitions.append((col, heights[i] + .0025 * fraction))
        top = float(np.median([value for _, value in transitions])) if transitions else None
        inliers = [(col, value) for col, value in transitions if abs(value-top) <= .012]
        status = "colour_above" if gap_fraction > .18 or continuation[gap | upper].any() else "edge_unresolved"
        if status == "edge_unresolved" and len(inliers) >= 5 and .033 <= top <= .066:
            status = "short_candidate"
        candidates.append((dict(status=status, colour=colour, top_mm=None if top is None else round(top*1000, 1),
                                edge_columns=len(inliers), gap_colour_pct=round(100*gap_fraction)), inliers))
    if len(candidates) != 1:
        return dict(status="ambiguous_colour" if candidates else "no_supported_face")
    result, inliers = candidates[0]
    if trace is not None and inliers:
        trace["edge_pixels"] = np.array([pixels[np.argmin(abs(heights-value)), col] for col, value in inliers])
    return result


def consensus(votes):
    counts = Counter((colour, height) for _, colour, height in votes)
    if not counts:
        return None
    (colour, height), n = counts.most_common(1)[0]
    if n < 3 or n < .72 * len(votes):
        return None
    return dict(colour=colour, height=height, agreeing=n, votes=len(votes),
                mean_fit=round(float(np.mean([q for q, c, h in votes if (c, h) == (colour, height)])), 4))


def classify(folder, tracks):
    lens = json.loads(LENS.read_bytes())
    lens["fixed_height_m"] = .0862
    offset, _ = clock_offset(json.loads((folder/"clock-exchanges.json").read_bytes()))
    poses = read_pose(folder, offset, .125)
    _, indices = np.unique(poses[:, 0], return_index=True)
    poses = poses[indices]
    legacy, faces = [[] for _ in tracks], [[] for _ in tracks]
    templates = [[[] for _ in OFFSETS] for _ in tracks]
    centres = np.asarray([d["proposed_m"] for d in tracks])
    sampled = 0
    if not tracks:
        return dict(sampled=sampled, detections=[])
    with tarfile.open(folder/"robot.tar") as archive:
        members = {m.name.removeprefix("./"): m for m in archive if m.isfile()}
        clocks = [json.loads(payload) for name, item in members.items() if name.startswith("onboard-camera/clocks-")
                  and name.endswith(".ctr") for _, payload in read_records(archive.extractfile(item))]
        clock = np.median([r["boottime_ns"]-(r["monotonic_before_ns"]+r["monotonic_after_ns"])/2
                           for r in clocks if "boottime_ns" in r])
        last = -math.inf
        for name, item in sorted(members.items()):
            if not name.startswith("onboard-camera/camera-") or not name.endswith(".ctr"):
                continue
            for record, payload in read_records(archive.extractfile(item)):
                meta = record["metadata"]
                if not meta.get("image_parameters_usable"):
                    continue
                t = (record["source_ns"]-clock)/1e9
                if t-last < .24 or (pose := pose_at(poses, t)) is None:
                    continue
                last = t
                sampled += 1
                xy, yaw = pose
                transform = rotation(-yaw)
                locations = (centres-xy) @ transform - [.0975+lens["parameters"][7], 0.]
                mask = (np.linalg.norm(locations, axis=1) >= .24) & (np.linalg.norm(locations, axis=1) <= 1.70)
                if not mask.any():
                    continue
                img = rgb_from_record({**meta, "colour_space": meta["color_space"]}, payload)
                for i in np.flatnonzero(mask):
                    local = locations[i]
                    old = estimate(img, lens, local, -yaw, maximum_range_m=1.72)
                    if height := grounded_height(img, lens, local, yaw, old):
                        legacy[i].append((1., old["colour"], height))
                    if (face := rgb_face(img, lens, local)).get("height_class"):
                        faces[i].append((1., face["colour"], face["height_class"]))
                    for k, shift in enumerate(OFFSETS @ transform):
                        if hypothesis := shape_template(img, lens, local+shift):
                            templates[i][k].append(hypothesis)
    detections = []
    for i, row in enumerate(tracks):
        fixed = [consensus(votes) for votes in templates[i]]
        choices = [k for k, decision in enumerate(fixed) if decision is not None]
        best = max(choices, key=lambda k: fixed[k]["agreeing"] * fixed[k]["mean_fit"]
                   - 20 * np.linalg.norm(OFFSETS[k]), default=0)
        detections.append(dict(row, grounded_strip=consensus(legacy[i]), full_face=consensus(faces[i]),
                               fixed_template=fixed[0], refined_template=fixed[best],
                               refined_m=(centres[i]+OFFSETS[best]).tolist()))
    return dict(sampled=sampled, detections=detections)


def assessment(result, course):
    outputs = {}
    for method in ("grounded_strip", "full_face", "fixed_template", "refined_template"):
        position = "refined_m" if method == "refined_template" else "proposed_m"
        selected = [row for row in result["detections"] if row[method] is not None]
        spatial = score_map(selected, course["layout"], position)
        class_ok = colour_ok = joint_ok = 0
        errors = {}
        for sign, row in spatial["matches"].items():
            _, _, nominal, colour = course["layout"][sign]
            good_class = row[method]["height"] == CLASSES[nominal]
            good_colour = row[method]["colour"] == colour
            class_ok += good_class
            colour_ok += good_colour
            joint_ok += good_class and good_colour
            if not (good_class and good_colour):
                errors[sign] = row[method]
        outputs[method] = dict(found=spatial["found"], joint_correct=joint_ok, class_correct=class_ok,
                               colour_correct=colour_ok, wrong_class_or_colour=errors, missing=spatial["missing"],
                               false_tracks=len(spatial["unmatched"]), median_error_mm=spatial["median_error_mm"])
    return outputs


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archives", nargs="+", type=Path)
    parser.add_argument("--spatial", type=Path, required=True)
    parser.add_argument("--course", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    course = json.loads(args.course.read_bytes())
    spatial = json.loads(args.spatial.read_bytes())
    results = {}
    for folder in args.archives:
        tracks = compact_proposals(spatial[folder.name]["maps"], course)
        result = classify(folder, tracks)
        result["assessment"] = assessment(result, course)
        results[folder.name] = result
        print(folder.name, len(tracks), result["assessment"], flush=True)
    args.output.write_text(json.dumps(results, indent=2, allow_nan=False) + "\n", encoding="utf-8")
