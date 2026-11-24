"""Pass one counterfactual through the verified competition perception and route code."""
import argparse
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import sys
from threading import Lock
from types import ModuleType, SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np


FIXTURE = Path(__file__).resolve().parent
ROOT = FIXTURE.parents[3]
PRODUCTION = ROOT / "src/competition/src/prod"
SLOT = "right_40_100"
DIRECTION = "COUNTER"
LATE_ONSET_S = 7.220
VARIANTS = {
    "recorded": {},
    "red": {"colour": "RED"},
    "green": {"colour": "GREEN"},
    "green-stale": {"colour": "GREEN", "age_offset_s": .25},
    "late-appearance": {"colour": "GREEN", "lidar_onset_s": LATE_ONSET_S, "camera_onset_s": LATE_ONSET_S},
    "late-camera": {"colour": "GREEN", "camera_onset_s": LATE_ONSET_S},
}


def camera(analyzer_class, settings):
    path = PRODUCTION / "robot_core/cammanager.py"
    spec = importlib.util.spec_from_file_location("offline_competition_camera", path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {"libcamera": ModuleType("libcamera")}):
        spec.loader.exec_module(module)
    reader = object.__new__(module.CamManager)
    reader._mask_cache = module._MaskCache()
    reader._buf_lock = Lock()
    # Create the application-facing analyser with I/O disabled. Supply only
    # the actual in-memory reader method once the constructor has returned.
    with patch.object(settings, "no_camera_color", True):
        analyzer = analyzer_class(settings)
    analyzer.mgr = SimpleNamespace(analyze_patch_at_time=reader.analyze_patch_at_time)
    analyzer.enabled = True
    return analyzer, reader


def load_recording():
    input_text = (FIXTURE / "replay-media/injection.js").read_text(encoding="utf-8")
    metadata = json.loads(input_text.split("=", 1)[1].strip().rstrip(";"))
    with np.load(FIXTURE / "results/recorded-patches.npz", allow_pickle=False) as pack:
        frames = {key: pack[key] for key in ("patches", "origins", "supportXY", "supportRGB", "anglesAndXY", "sourceFrame")}
    with np.load(FIXTURE / "results/recorded-scans.npz", allow_pickle=False) as pack:
        scans = {key: pack[key] for key in ("raw", "pose", "angles")}
    assert [row["seq"] for row in metadata["frames"]] == frames["sourceFrame"].tolist()
    return metadata, frames, scans


def exposure_planes(index, stamp_s, frames, field, pillar, profile=None):
    x, y = frames["origins"][index]
    image = np.zeros((1100, 1100, 3), np.uint8)
    image[y:y+150, x:x+150] = frames["patches"][index]
    pixel_x, pixel_y = frames["supportXY"][index].T
    image[pixel_y, pixel_x] = frames["supportRGB"][index]
    if pillar is not None:
        image = field.frame(frames["anglesAndXY"][index], [pillar], image)
    if profile is not None:
        image = profile.expose(image)
    yuv = cv2.cvtColor(image, cv2.COLOR_RGB2YUV_I420).ravel()
    size = 1100**2
    y, u, v = np.split(yuv, (size, size+size//4))
    return int(round(stamp_s*1e9)), y.reshape(1100, 1100), u.reshape(550, 550), v.reshape(550, 550)


def run_variant(metadata, frames, scans, field, api, settings, *, colour=None,
                lidar_onset_s=0., camera_onset_s=0., age_offset_s=0., profile=None, lidar_fault=None):
    from robot_core import navigation_global as nav
    from lidar_disturbance import LidarDisturbance
    from pillar_profile import PillarProfile
    from virtual_field import insert_scan

    nav.reset_competition_navigation()
    # The recorded approach supplies changing geometry. This fixture isolates
    # the vote within an open confirmation window, independent of stop entry.
    nav._HYBRID_STATE.color_confirmation_start_t = metadata["frames"][0]["t"]
    settings.sign_timing_enabled = True
    analyzer, reader = camera(api.CameraColorAnalyzer, settings)
    pillar = dict(metadata["pillar"], color=colour) if colour is not None else None
    effects = PillarProfile(**profile) if profile is not None else None
    disturbance = LidarDisturbance(**lidar_fault) if lidar_fault is not None else None
    if pillar is not None and effects is not None:
        pillar = dict(effects.geometry(pillar), profile=effects)
    exposure_times = [frame["t"] for frame in metadata["frames"]]
    events, votes = [], []
    route_decision = None
    for capture, (scan, raw, vehicle_pose, geometry) in enumerate(zip(
            metadata["scanComparisons"], scans["raw"], scans["pose"], scans["angles"], strict=True)):
        time_s = scan["t"]
        x, y, yaw = vehicle_pose
        c, s = math.cos(yaw), math.sin(yaw)
        origin = vehicle_pose[:2] + .0975*np.array([c, s])
        bearings = geometry[0]+yaw+np.arange(len(raw))*geometry[1]
        disturbed, shifted = (disturbance.apply(origin,bearings,bearings-yaw,raw) if disturbance else
                              (raw,None))
        effective = disturbed
        changed = 0
        if pillar is not None and time_s >= lidar_onset_s:
            effective, mask = insert_scan(origin, bearings, disturbed, [pillar], profile=effects, capture=capture)
            np.testing.assert_array_equal(effective[~mask], disturbed[~mask])
            changed = int(mask.sum())
        valid = np.isfinite(effective) & (effective >= settings.lidar_min_range_m)
        points = origin + np.column_stack((np.cos(bearings[valid]), np.sin(bearings[valid])))*effective[valid, None]
        pose = api.Pose(t=time_s, x=x, y=y, h=math.degrees(yaw))
        rows, hits, clusters, _ = api.detect_obstacle_slots(points, settings, set(), pose)
        event = dict(scan_time_s=time_s, changed_beams=changed, detected=SLOT in hits,
                     ranges_sha256=hashlib.sha256(effective.astype("<f8", copy=False).tobytes()).hexdigest())
        if shifted is not None:
            event.update(shifted_wall_beams=int(shifted.sum()),
                         distorted_ranges=int(np.count_nonzero(np.isfinite(raw)&(disturbed!=raw))))
        events.append(event)
        if SLOT not in hits:
            continue
        query_s = time_s + settings.camera_color_delay_ms/1000
        # Replay only exposures that can be present when a full scan is
        # released, with its approximate 32 ms half-sweep after midpoint.
        available_s = time_s+.032
        frame_index = int(np.argmin([abs(t-query_s) if t <= available_s else math.inf for t in exposure_times]))
        stamp_s = exposure_times[frame_index]
        assert stamp_s <= available_s
        camera_pillar_enabled = pillar is not None and stamp_s >= camera_onset_s
        reader_stamp_s = stamp_s-age_offset_s
        reader.frame_buffer = [exposure_planes(frame_index, reader_stamp_s, frames, field,
                                                pillar if camera_pillar_enabled else None, effects)]
        local = (clusters[SLOT]-origin) @ np.array([[c,-s],[s,c]])
        answer = analyzer.analyze_cluster(local, np.full(len(local), time_s), SLOT)
        label = answer.get("label", "UNKNOWN")
        decision_sample, reason = nav._color_confirmation_measurement_sample(dict(
            real_measurement=True, measurement_id=str(frames["sourceFrame"][frame_index]), request_t=time_s,
            result_t=available_s, label=label, confidence=answer["confidence"], age_ms=answer.get("age_ms", math.nan)),
            available_s, settings)
        event.update(frame=int(frames["sourceFrame"][frame_index]), exposure_time_s=stamp_s,
                     reader_exposure_time_s=reader_stamp_s, scan_available_s=available_s,
                     camera_pillar_enabled=camera_pillar_enabled,
                     label=label, frame_age_ms=answer.get("age_ms"), sample_status=reason)
        if decision_sample is not None:
            votes.append(decision_sample)
            nav._HYBRID_STATE.color_confirmation_seen_measurement_ids.add(decision_sample["measurement_id"])
        winner = nav._color_confirmation_decision(votes, settings, timed_out=False)
        if winner and route_decision is None:
            slot = next(row for row in rows if row["id"] == SLOT)
            slot = dict(slot, current=True, known=True, known_color=winner["color"])
            decision = next(d for d in nav._gate_decisions(DIRECTION, [slot], settings).values()
                            if SLOT in d["obstacle_ids"])
            section = nav._project_slot(slot, DIRECTION)
            side, clearance = nav._pass_side_by_lane(decision["lane_m"], section, DIRECTION)
            route_decision = dict(time_s=available_s, label=winner["color"], vote_ids=winner["vote_ids"],
                                  lane=decision["lane_name"], lane_m=decision["lane_m"],
                                  passing_side=side, signed_nominal_lane_gap_m=clearance)
    return dict(route_decision=route_decision, events=events, accepted_votes=len(votes))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--cases", type=Path, help="MATLAB-generated replay case manifest")
    args = parser.parse_args()
    output = args.output
    sys.path[:0] = [str(PRODUCTION), str(FIXTURE / "camera")]
    from robot_core import perception as api
    from virtual_field import VirtualField

    cv2.setNumThreads(1)
    with patch("sys.platform", "linux"):
        settings = api.parse_args(["--no-drive-control", "--race-mode", "obstacle",
                                   "--navigation-direction", "counter", "--no-camera-color"])
    field = VirtualField(json.loads((FIXTURE / "camera/lens.json").read_bytes()))
    metadata, frames, scans = load_recording()
    variants = json.loads(args.cases.read_bytes()) if args.cases else VARIANTS
    results = {name: run_variant(metadata, frames, scans, field, api, settings, **variant)
               for name, variant in variants.items()}
    output.parent.mkdir(parents=True, exist_ok=True)
    provenance = dict(fixture_run=metadata["run"], package_manifest_sha256=hashlib.sha256(
        (ROOT / "src/competition/source-manifest.json").read_bytes()).hexdigest())
    output.write_text(json.dumps(dict(provenance=provenance, slot=SLOT, variants=variants, results=results,
                                      evaluation="fixed trajectory and isolated colour confirmation window"),
                                 indent=2, allow_nan=False)+"\n", encoding="utf-8")
    if args.cases:
        print(f"Processed {len(results)} cases across {len(scans['raw'])} recorded sweeps.")
        return
    assert not any(event["detected"] for event in results["recorded"]["events"])
    assert all(results[a]["events"][i]["ranges_sha256"] == results[b]["events"][i]["ranges_sha256"]
               for a, b in (("red", "green"), ("green", "green-stale")) for i in range(len(scans["raw"])))
    assert results["green-stale"]["accepted_votes"] == 0
    assert results["green-stale"]["route_decision"] is None
    assert all(event["sample_status"] == "stale_frame" for event in results["green-stale"]["events"])
    assert results["red"]["route_decision"]["label"] == "RED"
    assert results["red"]["route_decision"]["passing_side"] == "right_outer"
    assert results["green"]["route_decision"]["label"] == "GREEN"
    assert results["green"]["route_decision"]["passing_side"] == "left_inner"
    first_late_hit = next(e for e in results["late-appearance"]["events"] if e["detected"])
    assert first_late_hit["scan_time_s"] >= LATE_ONSET_S
    assert first_late_hit["scan_time_s"] > results["green"]["events"][0]["scan_time_s"]
    early_scans = [e for e in results["late-appearance"]["events"] if e["scan_time_s"] < LATE_ONSET_S]
    assert early_scans and all(e["changed_beams"] == 0 for e in early_scans)
    late_camera = results["late-camera"]["events"]
    assert all(e["ranges_sha256"] == ref["ranges_sha256"] for e, ref in zip(late_camera, results["green"]["events"], strict=True))
    assert not any(e["camera_pillar_enabled"] for e in late_camera if e["exposure_time_s"] < LATE_ONSET_S)
    assert any(e["label"] == "GREEN" for e in late_camera if e["camera_pillar_enabled"])
    for name, result in results.items():
        count = sum(event["detected"] for event in result["events"])
        print(name, count, "/",len(scans["raw"]), "scans,", result["accepted_votes"], "votes,", result["route_decision"])


if __name__ == "__main__":
    main()
