"""Export frame-level diagnostics from saved survey runs for a local browser viewer."""

import argparse
import base64
from bisect import bisect_left
import json
import math
from pathlib import Path
import shutil
import tarfile

import numpy as np

from compare_survey_decisions import grouped_observations, prepared_observations
from score_survey_frames import (LENS, clock_offset, cv2, depth_at, depth_evidence, depth_projection, estimate, grounded_height,
                                lidar_evidence, load_lidar, local_chroma, near_face, projected_columns, rays_at, read_depth, read_pose,
                                read_records, rgb_face, rgb_from_record, rotation, slots)
from analyze_obstacle_height import FX, FY
from depth_area_shape import depth_area_shape
from depth_contrast_shape import depth_contrast_shape
from depth_face_fit import fit_depth_face
from depth_height_templates import depth_height_templates, nominal_depth_height_guides
from depth_slot_cluster import slot_cluster
from survey_appearance_replay import shape_template, short_sign_edge
from survey_fusion_benchmark import independent, ready, two_cues
from survey_perception_models import LENS_HEIGHT, U, V, decode, dynamic_floor


def encode(array):
    return base64.b64encode(np.ascontiguousarray(array).tobytes()).decode("ascii")


def same_reading(actual, saved):
    return actual.keys() == saved.keys() and all(
        math.isclose(value, saved[key], abs_tol=1e-7) if isinstance(value, float) else value == saved[key]
        for key, value in actual.items())


def mark_pixels(trace, background=0):
    if "pixels" not in trace:
        return ""
    pixels = trace["pixels"]
    marks = np.zeros(pixels.shape[:2], dtype=np.int16)
    if background:
        marks[:, -background:] = 1
    if "supported" in trace:
        positive = trace["supported"]
        if positive.ndim == 3:
            marks[:, :positive.shape[1]][positive[:, :, 0]] = 2
            marks[:, :positive.shape[1]][positive[:, :, 1]] = 3
        else:
            marks[:, :positive.shape[1]][positive] = 4
    if "scores" in trace:
        for i in range(2):
            supported = (trace["scores"][:, :, i] >= .12) & trace["usable"]
            marks[:, :supported.shape[1]][supported] = 2 + i
    if "component" in trace:
        marks[trace["component"]] = 4
    valid = trace["valid"]
    return encode(np.column_stack((np.round(pixels[valid] * 10), marks[valid])).astype("<i2"))


def rgb_height_guides(lens, centre, yaw):
    """Project nominal heights on the same near face the detector samples."""
    angle = math.atan2(centre[1], centre[0])
    offsets = np.linspace(-.9, .9, 15) * math.atan2(.025, np.linalg.norm(centre))
    directions = np.column_stack((np.cos(angle + offsets), np.sin(angle + offsets)))
    horizontal = directions * near_face(directions, centre, yaw)[:, None]
    return projected_columns(horizontal, np.array([0., .05, .10, .15]), lens).round(2).tolist()


def trace_rgb(image, lens, pose, goal, refined, *, check_short=False):
    xy, heading = pose
    lens_offset = [.0975 + lens["parameters"][7], 0.]
    local = (goal - xy) @ rotation(-heading) - lens_offset
    edge, base, face, fallback, template = {}, {}, {}, {}, {}
    primary = estimate(image, lens, local, -heading, maximum_range_m=1.75, trace=edge)
    colour = primary.get("colour") or local_chroma(image, local, -heading, lens, trace=fallback)
    grounded = grounded_height(image, lens, local, heading, primary, trace=base)
    front = rgb_face(image, lens, local, trace=face)
    if not front:
        face.pop("component", None)
    silhouette_centre = ((refined - xy) @ rotation(-heading) - lens_offset) if refined is not None else local
    decision = shape_template(image, lens, silhouette_centre, trace=template)
    # Keep the range fixed while checking a narrow bearing neighbourhood. This
    # is a diagnostic of missed alignment, with no authority over fusion.
    witnessed = []
    for degrees in (-5, -3, -1.5, 0, 1.5, 3, 5):
        test = {}
        centre = local @ rotation(math.radians(degrees))
        choice = shape_template(image, lens, centre, trace=test)
        if choice:
            witnessed.append((choice[0]-.025*abs(degrees), degrees, choice, test))
    witnessed.sort(key=lambda item: item[0], reverse=True)
    bearing = None
    bearing_trace = {}
    if witnessed:
        score, degrees, choice, bearing_trace = witnessed[0]
        conflict = any(score-other_score < .065 and (candidate[1:] != choice[1:] or abs(degrees-other_angle) > 3)
                       for other_score, other_angle, candidate, _ in witnessed[1:])
        bearing = dict(degrees=degrees, choice=choice, conflict=conflict)
    short_trace = {}
    short = short_sign_edge(image, lens, local, -heading, trace=short_trace) if check_short else None
    short_layer = ""
    if "pixels" in short_trace:
        pixels, valid = short_trace["pixels"], short_trace["valid"]
        marks = np.zeros(pixels.shape[:2], dtype=int)
        body, gap, upper = short_trace["bands"]
        marks[body, :9] = 2 if short.get("colour") == "red" else 3 if short.get("colour") == "green" else 0
        marks[gap, :9] = 1
        shown = valid & (body | gap | upper)[:, None]
        points = np.column_stack((pixels[shown], marks[shown]))
        if "edge_pixels" in short_trace:
            points = np.vstack((points, np.column_stack((short_trace["edge_pixels"], np.full(len(short_trace["edge_pixels"]), 4)))))
        short_layer = encode(np.round(points * [10, 10, 1]).astype("<i2"))
    return dict(colour=colour, primary=primary, grounded=grounded, face=front, silhouette=decision, short_sign=short,
                measured_edge=edge["top_pixels"].round(2).tolist() if check_short and "top_pixels" in edge else None,
                template_fit=template.get("tests", []), bearing_search=bearing,
                layers={"edge": mark_pixels(edge, 2), "base": mark_pixels(base, 2), "face": mark_pixels(face),
                        "fallback": mark_pixels(fallback, 2), "template": mark_pixels(template, 4),
                        "bearing": mark_pixels(bearing_trace, 4), "short": short_layer})


def depth_boundary(codes, trace, coefficients):
    """Bracket the upper face using the stable interior range instead of edge returns."""
    if "component" not in trace or "top_row" not in trace:
        return None
    top = trace["top_row"]
    body = trace["component"][top+1:top+5]
    columns = np.flatnonzero(body.sum(axis=0) >= 2)
    if len(columns) < 3 or top < 2:
        return None
    distance = decode(codes, axial=True)
    core_range = float(np.median(distance[top+1:top+5][body]))
    valid = (codes[:, columns] > 0) & (codes[:, columns] < 255)
    band = max(.032, .075*core_range)
    near = valid & (abs(distance[:, columns]-core_range) <= band)
    normal = np.count_nonzero(near, axis=1) >= max(2, math.ceil(len(columns)*.55))
    row = next((r for r in range(max(1, top-2), min(99, top+4)) if normal[r] and normal[r+1]), None)
    if row is None or normal[row-1]:
        return None
    far = valid[row-1] & (distance[row-1, columns] > core_range+band)
    if np.count_nonzero(far) < max(2, math.ceil(len(columns)*.5)):
        return None
    intercept, slope = coefficients[:2]
    def height(y):
        vertical = V[y, columns] - intercept - slope*U[y, columns]
        return round(1000*(LENS_HEIGHT+core_range*float(np.median(vertical))), 1)
    return dict(body_range_mm=round(1000*core_range), rows=[row-1, row],
                columns=columns.tolist(), heights_mm=[height(row), height(row-1)])


def depth_neighbourhood(codes, pose, goal, side, coefficients, trace, *, radius_m=.20):
    """Select measured 3D returns in a floor-plane circle about the nominated slot."""
    forward, lateral, _, _ = depth_projection(pose, goal, side)
    axial = decode(codes, axial=True)
    intercept, slope = coefficients[:2]
    distance = np.hypot(axial-forward, axial*U-lateral)
    height = LENS_HEIGHT + axial*(V-intercept-slope*U)
    above = (codes > 0) & (codes < 255) & (distance <= radius_m) & (height > 0)
    near_floor = above & (height <= .008)
    trace.update(area=above, area_near_floor=near_floor)
    area = dict(radius_mm=round(radius_m*1000), above=int(above.sum()), near_floor=int(near_floor.sum()),
                target_forward_m=float(forward), target_lateral_m=float(lateral), mount_height_m=LENS_HEIGHT,
                focal_px=[FX, FY], floor_coefficients=list(coefficients[:2]))
    return area, axial, above


def trace_depth(sample, pose, goal, side, mount, *, include_area=False, include_cluster=False, cluster_floor=None,
                template_island=None, template_slots=None):
    if sample is None:
        return None
    turn, nominal = mount
    trace = {}
    floor = dynamic_floor(sample[0], turn, nominal, trace=trace)
    result = depth_evidence(sample, pose, goal, side, mount, floor, trace=trace) if pose is not None else {}
    codes = np.rot90(sample[0][0], turn)
    coefficients = (floor or nominal)["coefficients"]
    area = face_fit = cluster = template = area_shape = contrast_shape = None
    height_guides = []
    if include_area and pose is not None:
        area, axial, above = depth_neighbourhood(codes, pose, goal, side, coefficients, trace)
        face_fit = fit_depth_face(codes, axial, above, area, pose, goal, side, trace)
        source = "current" if floor else "calibrated"
        cluster_area = area
        if cluster_floor is not None and cluster_floor[1] not in ("current", "calibrated"):
            cluster_area, axial, above = depth_neighbourhood(codes, pose, goal, side, cluster_floor[0], trace)
            source = cluster_floor[1]
            cluster_area["floor_reference"] = source
        if include_cluster:
            cluster = dict(slot_cluster(codes, axial, above, cluster_area, trace), floor_reference=source)
            if cluster_area is not area:
                cluster["floor_coefficients"] = cluster_area["floor_coefficients"]
        if template_island is not None:
            _, _, offset, yaw = depth_projection(pose, goal, side)
            origin = pose[0]+offset@rotation(pose[1])
            template = depth_height_templates(codes, axial, cluster_area, pose, origin, yaw, goal,
                                              template_island, trace=trace)
            area_shape = depth_area_shape(codes, axial, above, cluster_area, origin, pose[1]+yaw, goal,
                                          template_island, slots=template_slots, trace=trace)
            contrast_shape = depth_contrast_shape(codes, axial, above, cluster_area, origin, pose[1]+yaw, goal,
                                                  slots=template_slots, trace=trace)
            height_guides = nominal_depth_height_guides(origin, pose[1]+yaw, goal, cluster_area["floor_coefficients"])
        area = cluster_area
    masks = {key: encode(np.packbits(trace[key].ravel())) for key in ("floor_samples", "candidates", "component", "columns",
                                                                       "area", "area_near_floor", "fit_face", "fit_edge", "fit_clear",
                                                                       "cluster_core", "cluster_fringe", "cluster_edge",
                                                                       "template_body", "template_clear", "template_conflict",
                                                                       "area_shape_body", "area_shape_edge", "area_shape_clear",
                                                                       "area_shape_conflict", "area_shape_floor",
                                                                       "contrast_seed", "contrast_face", "contrast_fringe", "contrast_clear",
                                                                       "contrast_background_255")
             if key in trace}
    return dict(codes=encode(codes), masks=masks, dt_ms=round(sample[1]*1000, 2), floor=floor, result=result,
                bearing_deg=round(trace["bearing_deg"], 1) if pose is not None else None,
                forward_m=round(trace["forward_m"], 3) if pose is not None else None,
                top_row=trace.get("top_row"), top_columns=trace.get("top_columns", np.empty(0)).tolist(),
                boundary=depth_boundary(codes, trace, coefficients), area=area, face_fit=face_fit, cluster=cluster,
                height_template=template, area_shape=area_shape, contrast_shape=contrast_shape, height_guides=height_guides)


def trace_lidar(scan, goal, layout):
    if scan is None:
        return None
    rays, _, _ = scan
    origins, directions, distance = rays
    ends = origins + directions * distance[:, None]
    trace = {}
    evidence = lidar_evidence(rays, goal, trace=trace)
    selected = trace["intersects"]
    kinds = np.zeros(len(distance), dtype=np.int16)
    for i, kind in enumerate(("hit", "clear", "blocked"), 1):
        kinds[trace[kind]] = i
    examined = np.column_stack((np.round(np.column_stack((origins[selected], ends[selected]))*1000), kinds[selected]))
    obstruction = None
    if blocked := np.flatnonzero(trace["blocked"]).tolist():
        chosen = blocked[len(blocked)//2]
        hit = ends[chosen]
        entrance = origins[chosen] + directions[chosen]*trace["near"][chosen]
        label = min(layout, key=lambda sign: math.dist(hit, layout[sign][:2]))
        obstruction = dict(hit=hit.tolist(), entrance=entrance.tolist(), range_mm=int(round(distance[chosen]*1000)),
                           short_mm=int(round((trace["near"][chosen]-distance[chosen])*1000)),
                           near_sign=label if math.dist(hit, layout[label][:2]) <= .125 else None)
    # Allow for returns outside the drawn field without overflowing the stored millimetres.
    return dict(points=encode(np.round(ends * 1000).clip(-32768, 32767).astype("<i2")),
                rays=encode(examined.clip(-32768, 32767).astype("<i2")), evidence=evidence, obstruction=obstruction)


def read_selected_rgb(archive, members, timestamps):
    clock = np.median([r["boottime_ns"]-(r["monotonic_before_ns"]+r["monotonic_after_ns"])/2
                       for name, item in members.items() if name.startswith("onboard-camera/clocks-")
                       and name.endswith(".ctr") for _, payload in read_records(archive.extractfile(item))
                       if "boottime_ns" in (r := json.loads(payload))])
    found = set()
    for name, item in sorted(members.items()):
        if not name.startswith("onboard-camera/camera-") or not name.endswith(".ctr"):
            continue
        with archive.extractfile(item) as binary, archive.extractfile(members[name + ".index.jsonl"]) as index:
            for raw in index:
                entry = json.loads(raw)
                available = entry["available_ns"] / 1e9
                i = bisect_left(timestamps, available - .35)
                if i == len(timestamps) or timestamps[i] > available + .02:
                    continue
                binary.seek(entry["offset"])
                record, payload = next(read_records(binary))
                capture = (record["source_ns"] - clock) / 1e9
                k = bisect_left(timestamps, capture - 1e-6)
                if k == len(timestamps) or abs(timestamps[k] - capture) > 1e-6 or timestamps[k] in found:
                    continue
                found.add(timestamps[k])
                meta = record["metadata"]
                yield timestamps[k], rgb_from_record({**meta, "colour_space": meta["color_space"]}, payload)
    if missing := set(timestamps) - found:
        raise ValueError(f"Failed to locate {len(missing)} exact source frames in {archive.name}")


def target_samples(rows, start, end, focus):
    span = [r for r in rows if start <= r["robot_s"] <= end]
    if len(span) < 3:
        span = rows[:9]
    if not span:
        return []
    stamps = list(np.linspace(span[0]["robot_s"], span[-1]["robot_s"], 13)) + focus
    chosen = {min(range(len(span)), key=lambda i: abs(span[i]["robot_s"]-stamp)) for stamp in stamps}
    return [span[i] for i in sorted(chosen)]


def export_run(folder, prefix, analysis, camera_calibration, targets, layout, full_map, verification, fusion, output):
    code = folder.name.rsplit("-", 1)[-1]
    drive = json.loads((analysis/(prefix+"-drive.json")).read_bytes())
    holds = {item["section"]: item for item in drive["completion"]["demo_observations"]}
    first_hold = holds["bottom"]["brake_t"]
    model = analysis/(prefix+"-models.json")
    profiles = {int(k): v for k, v in json.loads((analysis/"depth-class-profile-transfer.json").read_bytes())["profiles"].items()}
    original = json.loads(model.read_bytes())["observations"]
    originals = {(r["robot_s"], r["slot"]): r for r in original}
    reference = fusion["first_hold_release"][model.stem]
    groups = list(grouped_observations(prepared_observations(model, True, False, 132, profiles)))
    descriptors = {}
    requested = {}
    lens = json.loads(LENS.read_bytes())
    lens["fixed_height_m"] = .0862
    for sign in (*"ABCDEFGH", "Empty control"):
        empty = sign == "Empty control"
        series = sorted([r for group in groups for r in group
                         if r["sign"] == sign or (empty and r["slot"] == "right_40_100")], key=lambda r: r["robot_s"])
        if not series:
            continue
        slot = series[0]["slot"]
        goal = targets[slot]
        primary = holds[slot.split("_", 1)[0]]
        decisions = reference.get(sign, {}).get("decisions", {})
        if empty:
            candidates = [item["decisions"] for item in fusion["evaluation"][model.stem]["complete"]["encounters"]
                          if item["slot"] == slot and item["decisions"]]
            decisions = candidates[0] if candidates else {}
        event = decisions.get("two_cues_with_veto", {}).get("available_robot_s", primary["release_t"] + 1.6)
        focus = [primary["rest_t"]+.08, primary["release_t"]-.035, event]
        if sign == "F":
            focus.append(holds["right-near"]["rest_t"]+.24)
        start = primary["brake_t"]-1.1
        end = max(primary["release_t"]+1., event+.6, *focus)
        frames = target_samples(series, start, end, focus)
        matched = verification["matched"].get(sign)
        source_track = None if empty else min(full_map["detections"], key=lambda r: math.dist(r["refined_m"], goal))
        if source_track is not None and math.dist(source_track["refined_m"], goal) > .105:
            source_track = None
        descriptors[sign] = dict(slot=slot, goal=goal.tolist(), height_mm=series[0]["height_mm"],
                                 expected=series[0]["expected_colour"], matched=matched,
                                 map_candidate=source_track, decisions=decisions, frames=[None]*len(frames),
                                 hold=[primary["rest_t"], primary["release_t"]],
                                 close_hold=[holds["right-near"]["rest_t"], holds["right-near"]["release_t"]] if sign == "F" else None)
        encounter = [group for group in groups if group[0]["slot"] == slot]
        for i, row in enumerate(frames):
            group = next(group for group in encounter if any(member is row for member in group))
            stamp = ready(row)
            votes = independent([r for r in group if stamp - 1.4 <= ready(r) <= stamp])
            requested.setdefault(row["robot_s"], []).append((sign, i, row, votes))

    offset, _ = clock_offset(json.loads((folder/"clock-exchanges.json").read_bytes()))
    poses = read_pose(folder, offset, .125)
    _, indices = np.unique(poses[:, 0], return_index=True)
    poses = poses[indices]
    with tarfile.open(folder/"robot.tar") as archive:
        members = {m.name.removeprefix("./"): m for m in archive if m.isfile()}
        lidar = load_lidar(archive, members)
        streams = {side: read_depth(archive, members, side) for side in camera_calibration}
        try:
            for index, (stamp, image) in enumerate(read_selected_rgb(archive, members, sorted(requested))):
                photo = f"frames/{code}-{index:03d}.jpg"
                if not cv2.imwrite(str(output/photo), cv2.cvtColor(image, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 91]):
                    raise OSError(f"Could not write {photo}")
                for sign, i, row, votes in requested[stamp]:
                    case = descriptors[sign]
                    goal = np.array(case["goal"])
                    pose = np.array(row["rear_axle_m"]), math.radians(row["heading_deg"])
                    refined = case["map_candidate"]["refined_m"] if case["map_candidate"] else None
                    rgb = trace_rgb(image, lens, pose, goal, np.asarray(refined) if refined else None)
                    depth = {side: trace_depth(depth_at(stream, stamp), pose, goal, side, camera_calibration[side])
                             for side, stream in streams.items()}
                    laser = trace_lidar(rays_at(lidar, poses, stamp), goal, layout) if row.get("pose_reference", "optical") == "optical" else None
                    baseline = originals[stamp, row["slot"]]
                    if (rgb["colour"] != baseline["colour"] or rgb["grounded"] != baseline["grounded_rgb_class"]
                        or (laser["evidence"] if laser else None) != baseline["lidar"]
                        or any(not same_reading(view["result"] if view else {}, baseline["tof_dynamic"][side])
                               for side, view in depth.items())):
                        raise ValueError(f"Trace did not reproduce saved evidence for {code} {sign} at {stamp:.6f}")
                    case["frames"][i] = dict(t=stamp, ready=ready(row), photo=photo, mode=row["mode"], pose=row["rear_axle_m"],
                                             heading=row["heading_deg"], speed=row["speed_mps"], exposure=row["exposure_us"],
                                             range_m=row["range_m"], rgb=rgb, depth=depth, lidar=laser, votes=votes,
                                             window_call=two_cues(votes),
                                             height_votes={side: view.get("height_class") for side, view in row["tof_dynamic"].items()})
        finally:
            for _, _, stream in streams.values():
                stream.close()
    return dict(id=code, origin=first_hold, cases=descriptors, map_tracks=full_map["detections"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--analysis", required=True, type=Path)
    parser.add_argument("--calibration", required=True, type=Path)
    parser.add_argument("--archive-root", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output/"frames").mkdir(exist_ok=True)
    course = json.loads((args.analysis/"station-line-geometry.json").read_bytes())
    calibration = json.loads(args.calibration.read_bytes())["floors"]
    full = json.loads((args.analysis/"spatial-appearance-20261126.json").read_bytes())
    checked = json.loads((args.analysis/"spatial-verification-20261126.json").read_bytes())["spatial-appearance-20261126"]
    fusion = json.loads((args.analysis/"alternative-fusion-held-out-20261126.json").read_bytes())
    targets = {k: np.round(p+1.5, 3) for side in ("bottom", "left", "top", "right") for k, p in slots(side)}
    runs = []
    cv2.setNumThreads(1)
    for prefix, code in (("course-040-known", "4a9c35"), ("course-040-inner", "d08a8f"), ("course-040-33ms", "ac7046")):
        folder, = args.archive_root.glob(f"eight-sign-drive-*-{code}")
        verified = checked[folder.name]["anchored_colour_and_sparse_lidar"]
        result = export_run(folder, prefix, args.analysis, calibration, targets, course["layout"], full[folder.name], verified, fusion, args.output)
        (args.output/f"{code}.js").write_text(f"window.PERCEPTION_RUNS[{json.dumps(code)}] = "
                                             + json.dumps(result, separators=(",", ":"), allow_nan=False) + ";\n", encoding="utf-8")
        runs.append(code)
        print(f"Exported {code}: {sum(len(r['frames']) for r in result['cases'].values())} sensor inspections", flush=True)
    lens = json.loads(LENS.read_bytes())
    lens["fixed_height_m"] = .0862
    setup = dict(runs=runs, layout=course["layout"], island=course["inner_island"], field_size=course["field_size"], lens=lens)
    (args.output/"setup.js").write_text("window.PERCEPTION_RUNS = {};\nwindow.PERCEPTION_SETUP = "
                                       + json.dumps(setup) + ";\n", encoding="utf-8")
    for name in ("index.html", "style.css", "viewer.js", "calibration.js"):
        shutil.copyfile(Path(__file__).with_name("perception_inspector")/name, args.output/name)


if __name__ == "__main__":
    main()
