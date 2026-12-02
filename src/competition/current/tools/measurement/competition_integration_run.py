"""Record supervised competition missions on the Pi, including autonomous bay starts."""

import argparse
from bisect import bisect_right
import csv
from contextlib import ExitStack
from copy import copy
import json
import math
import os
from pathlib import Path
import shutil
import signal
from statistics import median
import subprocess
import sys
import time
import urllib.request
import uuid

from calibration_tracking import TrackingClient


ROOT = Path(__file__).resolve().parents[2]
COMPETITION_HTTP = "http://127.0.0.1:8970"
VIRTUAL_LAYOUTS = {
    "clear": (),
    "alternating": ("right_60_50=RED", "top_40_50=GREEN", "left_60_50=RED"),
    "offset": ("right_40_100=GREEN", "top_60_0=RED", "left_40_100=GREEN"),
    "bay-green": ("bottom_60_100=GREEN", "right_60_50=RED", "top_40_50=GREEN", "left_60_50=RED"),
}


def competition_args(key, log_root, drive, optical_url, *, stationary_prior=None, empty_field=False,
                     approach_mps=0.38, speed_controller=None, virtual_layout=None, bay_start=False, live_mission=False,
                     fast_steering=False, steering_bench=False, otos_travel_fallback=False,
                     target_model_max_duty=.40, actuation_hz=None, record_control_odometry=False,
                     otos_acquisition_process=False, motion_process=False, record_onboard_camera=False,
                     independent_localization=False, camera_overlap_sync=False, native_map_clock=False, direct_lidar=False,
                     course_laps=None, course_direction="counter", course_fast=False, course_sensors_only=False,
                     course_corner_study="stock"):
    bounds = [
        "--init-x-min", "-1.38", "--init-x-max", "-.92",
        "--init-y-min", "-1.16", "--init-y-max", "-.82",
        "--init-heading-min", "-14", "--init-heading-max", "14",
    ]
    if live_mission:
        if not bay_start or virtual_layout is not None or empty_field or stationary_prior is not None:
            raise ValueError("Live bay discovery requires autonomous startup and live obstacle observations")
        bounds = []
    elif bay_start:
        if virtual_layout is None:
            raise ValueError("Bay-start requires a declared virtual layout")
        bounds = [
            "--init-x-min", ".165", "--init-x-max", ".285",
            "--init-y-min", "-1.430", "--init-y-max", "-1.335",
            "--init-heading-min", "-12", "--init-heading-max", "12",
        ]
    elif stationary_prior is not None:
        if drive and course_laps is None:
            raise ValueError("A camera search prior is only used by the no-drive rehearsal")
        x, y, heading = stationary_prior
        bounds = [
            "--init-x-min", str(x - 1.5 - .14), "--init-x-max", str(x - 1.5 + .14),
            "--init-y-min", str(max(-1.47, y - 1.5 - .10)), "--init-y-max", str(y - 1.5 + .10),
            "--init-heading-min", str(heading - 13), "--init-heading-max", str(heading + 13),
            "--no-init-opposite-heading",
        ]
    race_state = ["--resume-completed-laps", "3", "--resume-bottom-lane", "center"]
    if virtual_layout is not None:
        race_state = ["--resume-completed-laps", "0", "--lab-virtual-obstacles"]
        if bay_start:
            race_state.append("--lab-rolling-bay-exit")
        for obstacle in VIRTUAL_LAYOUTS[virtual_layout]:
            race_state.extend(["--resume-obstacle", obstacle])
    startup = (["--race-mode", "auto", "--navigation-direction", "auto", "--direct-competition-control"]
               if live_mission else ["--race-mode", "obstacle", "--navigation-direction", course_direction, *race_state,
                                     "--no-startup-auto-classifier", "--no-init-simple-parking-start"])
    if course_laps is not None:
        startup.extend(["--direct-competition-control", "--smart-parking-laps", str(course_laps)])
        if course_fast:
            startup.extend(["--drivebase-current-forward-limit-mps", str(max(.95, approach_mps)),
                            "--drivebase-target-model-duty-margin", ".065",
                            "--navigation-full-lock-speed-mps", str(approach_mps)])
    diagnostics = (["--lab-course-sensors-only", "--no-camera-color", "--no-camera-color-debug-log",
                    "--no-lidar-timing-debug", "--no-lidar-scan-debug-log", "--no-obstacle-slot-debug-log",
                    "--no-lidar-apply-trace", "--web-payload-refresh-hz", "2"]
                   if course_sensors_only else ["--web-debug", "--lidar-deskew-diagnostic-log", "--lidar-timing-debug"])
    return [
        *startup,
        *(["--lab-course-corner-study", course_corner_study] if course_corner_study != "stock" else []),
        "--drivebase-motor-profile", "current-drive-brake",
        "--drivebase-speed-controller", speed_controller or ("target-model" if live_mission else "baseline"),
        "--competition-localization", "v98",
        "--drivebase-target-model-max-duty", str(target_model_max_duty),
        "--drive-control-rate", str(actuation_hz if actuation_hz is not None else (100.0 if live_mission else 75.0)),
        "--drive-command-max-speed-mps", str(approach_mps),
        "--navigation-obstacle-mode-max-speed-mps", str(approach_mps),
        "--deadman-source", "web", "--host", "127.0.0.1", "--port", "8970",
        "--stream-rate", "10", *diagnostics,
        "--integration-native-capture", str(log_root.parent / "acquisition.npz"),
        *(["--sign-timing-log", str(log_root.parent / "sign-decisions.jsonl")] if live_mission and record_onboard_camera else []),
        *(["--onboard-camera-recording", str(log_root.parent / "onboard-camera")] if record_onboard_camera else []),
        "--external-optical-url", optical_url,
        "--external-optical-key-file", str(key), "--log-root", str(log_root),
        *(["--navigation-fast-steering"] if fast_steering or steering_bench else []),
        *(["--navigation-otos-travel-fallback"] if otos_travel_fallback else []),
        *(["--record-control-odometry"] if record_control_odometry or otos_acquisition_process else []),
        *(["--motion-process"] if motion_process else []),
        *(["--independent-localization"] if independent_localization else []),
        *(["--native-map-clock"] if native_map_clock else []),
        *(["--direct-lidar"] if direct_lidar else []),
        *(["--camera-overlap-sync"] if camera_overlap_sync else []),
        *(["--otos-acquisition-process"] if otos_acquisition_process else []),
        *(["--lab-steering-bench-report", str(log_root.parent / "steering-bench.json")] if steering_bench else []),
        *bounds, *(["--no-navigation-corner-observation-stop"] if empty_field else []),
        *(["--enable-drive-control"] if drive else ["--no-drive-control", "--no-competition-start-gate"]),
    ]


def west_home_pose(pose):
    if not pose.get("valid") or not pose.get("stationary") or pose.get("reference") != "rear_axle_midpoint":
        return False
    x, y = pose["position_mm"]
    return 240 <= x <= 420 and 465 <= y <= 535 and abs(pose["heading_deg"]) <= 8


def bay_start_pose(pose, *, live_mission=False):
    if not pose.get("valid") or not pose.get("stationary") or pose.get("reference") != "rear_axle_midpoint":
        return False
    heading = (pose["heading_deg"] + 180) % 360 - 180
    if abs(heading) <= 12:
        return math.dist(pose["position_mm"], (1725.5, 115.0)) <= 55
    # Mirrored rear-axle setback from the 2000 mm end of the same physical bay.
    return live_mission and abs(heading) >= 168 and math.dist(pose["position_mm"], (1929.5, 115.0)) <= 55


def stationary_witness(tracking, timeout):
    deadline = time.monotonic() + timeout
    samples = []
    reason = "no frame received"
    while time.monotonic() < deadline:
        try:
            pose = tracking.request("/pose")
        except (OSError, ValueError) as exc:
            reason = str(exc)
            time.sleep(0.10)
            continue
        if (pose.get("valid") and pose.get("reference") == "rear_axle_midpoint"
                and 0 <= pose.get("age_ms", math.inf) <= 250 and pose.get("frame_id") is not None):
            reason = "pose stream did not remain stationary"
            stamp = pose["frame_host_ns"]
            if samples and (samples[-1]["camera"] != pose["camera"]
                            or stamp - samples[-1]["frame_host_ns"] > 450_000_000):
                samples.clear()
            if samples and stamp <= samples[-1]["frame_host_ns"]:
                time.sleep(0.10)
                continue
            samples.append(pose)
            samples = [sample for sample in samples[-7:] if stamp - sample["frame_host_ns"] <= 1_250_000_000]
            if len(samples) >= 5 and stamp - samples[0]["frame_host_ns"] >= 350_000_000:
                x, y = (median(s["position_mm"][axis] for s in samples) for axis in range(2))
                heading = pose["heading_deg"] + median(
                    (s["heading_deg"] - pose["heading_deg"] + 180) % 360 - 180 for s in samples)
                first = samples[0]
                if (math.dist(first["position_mm"], pose["position_mm"]) <= 6
                        and abs((first["heading_deg"] - pose["heading_deg"] + 180) % 360 - 180) <= 2
                        and all(math.hypot(x - s["position_mm"][0], y - s["position_mm"][1]) <= 6
                                and abs((heading - s["heading_deg"] + 180) % 360 - 180) <= 2 for s in samples)):
                    return dict(pose, stationary=True, stationary_samples=len(samples))
        else:
            views = pose.get("views", ())
            reason = ", ".join(f"Camera {v.get('camera')} {v.get('reason')}" for v in views) or str(pose.get("reason"))
        time.sleep(0.10)
    raise TimeoutError(f"No stable stationary rear-axle witness ({reason})")


def stop_owner(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=22)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=8)
    return proc.returncode


def steering_receipt_latencies(rows, start):
    receipts = {}
    for r in rows:
        if r["steering_applied_t"] and not r["steering_last_error"]:
            receipts.setdefault(r["steering_applied_seq"], float(r["steering_applied_t"]))
    latencies, outliers = [], []
    requested = 0
    for old, r in zip(rows, rows[1:]):
        seq = r["steering_desired_seq"]
        if (seq == old["steering_desired_seq"] or r["steering_tracking"] != "fast"
                or abs(float(r["steering"])-float(old["steering"])) <= .0001):
            continue
        requested += 1
        if seq in receipts and receipts[seq] >= float(r["steering_submit_t"]):
            ms = 1000*(receipts[seq]-float(r["steering_tracking_source_t"]))
            if ms < 0:
                raise RuntimeError("Steering receipt predates its OTOS sample")
            latencies.append(ms)
            if ms > 30:
                outliers.append(dict(time_s=float(r["t"])-start, age_ms=ms))
    return requested, latencies, outliers


def score_motion_rehearsal(folder):
    import numpy as np
    owner_file, = (folder / "robot").glob("*/motion-owner.json")
    owner = json.loads(owner_file.read_bytes())
    if owner.get("simulated_outputs") is not True:
        raise RuntimeError("The stationary rehearsal requires inhibited hardware outputs")
    start = owner["rehearsal_start"]
    with (owner_file.parent / "drive_debug_commands.csv").open(newline="") as stream:
        rows = [r for r in csv.DictReader(stream) if float(r["t"]) >= start+.3]
    if not rows or float(rows[-1]["t"]) < start+7.:
        raise RuntimeError("Too little qualified time for the motion rehearsal")
    times = [float(r["t"]) for r in rows]
    requested, latencies, outliers = steering_receipt_latencies(rows, start)
    # Minimum over full one-second windows. Include each removal boundary.
    minimum = min(bisect_right(times, t+1)-bisect_right(times, t)
                  for t in times if t+1 <= times[-1])
    def distribution(values):
        return dict(zip(("median","p95","p99","max"),map(float,np.percentile(values,(50,95,99,100))))) if values else {}
    expired = [float(r["t"])-start for r in rows if r["reason"] == "mission_command_expired"]
    other_holds = [dict(time_s=float(r["t"])-start, reason=r["steering_tracking_rejection"] or r["reason"])
                   for r in rows if r["steering_tracking"] != "fast"
                   and not (6. <= float(r["t"])-start <= 6.21 and r["reason"]=="mission_command_expired")]
    result = dict(owner=owner, ticks=len(rows), minimum_ticks_per_second=minimum,
                  tick_ms=distribution(list(1000*np.diff(times))),
                  changed_requests=requested, matched_receipts=len(latencies),
                  read_to_memory_writer_ms=distribution(latencies), over_30_ms=outliers,
                  authority_expiry_s=expired, unplanned_holds=other_holds)
    latency = result["read_to_memory_writer_ms"]
    result["qualified"] = (minimum >= 75 and result["tick_ms"]["p99"] <= 15
        and requested >= 100 and len(latencies) >= .90*requested
        and latency.get("p95", math.inf) <= 10 and latency.get("p99",math.inf) <= 20
        and any(6. <= t <= 6.21 for t in expired)
        and any(float(r["t"])-start > 6.21 and r["steering_tracking"]=="fast" for r in rows)
        and not other_holds and owner["trace_pause_starts"] == [2.,3.,4.]
        and not any(owner[k] for k in ("sensor_drops","trace_drops","recorder_drops")))
    (folder / "motion-timing.json").write_text(json.dumps(result,indent=2), encoding="utf-8")
    return result


def run_competition(args, folder, event, *, stationary, terminal_control=False, bay_start=False, steering_bench=False,
                    course_laps=None):
    command = [sys.executable, "-B", str(ROOT / "src/tests/perception_web_test.py"), *args]
    environment = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", PYTHONUNBUFFERED="1")
    timing = folder / "field-timing"
    timing.mkdir()
    environment["CARLTRON_TIMING_DIR"] = str(timing)
    event("timing_variant", mailbox="buffer-view", delay_source="cce16",
          recorder_cpu=environment.get("CARLTRON_RECORDER_CPU"),
          snapshot_timer=environment.get("CARLTRON_SNAPSHOT_TIMER"),
          cached_plan=environment.get("CARLTRON_SNAPSHOT_SLIM"),
          deskew_codec=environment.get("CARLTRON_FIELD_DESKEW_CODEC", "compressed"),
          sample_roles=["snapshot", "filter", "map-fit"])
    camera_bindings = Path.home() / "libcamera/build/src/py"
    if camera_bindings.is_dir():
        previous = environment.get("PYTHONPATH")
        environment["PYTHONPATH"] = os.pathsep.join([str(camera_bindings), *([previous] if previous else [])])
    event("runner_started", actuators=not stationary, terminal_control=terminal_control)
    console_path = folder / "competition-console.log"
    with console_path.open("xb") as console, ExitStack() as ownership:
        passed = ()
        if terminal_control:
            reader, writer = os.pipe()
            ownership.enter_context(os.fdopen(writer, "wb"))
            command += ["--lab-terminal-control-fd", str(reader)]
            passed = (reader,)
        with ExitStack() as startup:
            if passed:
                startup.callback(os.close, reader)
            proc = subprocess.Popen(command, cwd=ROOT, env=environment, stdout=console,
                                    stderr=subprocess.STDOUT, start_new_session=True, pass_fds=passed)
        observer = sampler = None
        try:
            try:
                observer_log = ownership.enter_context((timing / "observer.log").open("xb"))
                observer = subprocess.Popen(
                    ["taskset", "-c", "0", sys.executable, "-B",
                     str(ROOT / "tools/measurement/field_timing_observer.py"), str(proc.pid), str(timing)],
                    stdout=observer_log, stderr=subprocess.STDOUT, start_new_session=True)
            except OSError as exc:
                event("timing_observer_unavailable", error=str(exc))
            try:
                with (timing/"cpu-probe.log").open("xb") as probe_log:
                    sampler = subprocess.Popen(["nice", "-n", "18", "taskset", "-c", "3", str(ROOT/"probe_cpu"),
                        str(proc.pid), str(timing/"task-cpu.tsv"), str(timing/"task-cpu.json")],
                        stdout=probe_log, stderr=subprocess.STDOUT, start_new_session=True)
            except OSError as exc:
                event("cpu_probe_unavailable", error=str(exc))
            if terminal_control and not stationary:
                capture = "Recording LiDAR and OTOS." if "--lab-course-sensors-only" in args else "Recording both cameras."
                print(f"{capture} Competition will start automatically. Ctrl+C stops the batch.", flush=True)
            elif not stationary:
                print("Recording both cameras. Open http://127.0.0.1:8970/debug and hold W to drive.", flush=True)
            first = time.monotonic()
            deadline = first + (35 if steering_bench else 26 if stationary and "--motion-process" in args else 19 if stationary else 235)
            parked = False
            course_finished = False
            last_count = 0
            bay_preview = None
            bay_rejection = None
            while time.monotonic() < deadline:
                if proc.poll() is not None:
                    raise RuntimeError(f"Competition runner exited with {proc.returncode}")
                if not stationary or (bay_start and bay_preview is None and time.monotonic() > first + 7):
                    try:
                        with urllib.request.urlopen(f"{COMPETITION_HTTP}/mission-status", timeout=1.0) as response:
                            payload = json.load(response)
                        parking = payload.get("smart_parking", {})
                        departure = payload.get("unpark", {})
                        if course_laps is not None and not stationary:
                            race = payload.get("race_timing", {})
                            count = race.get("full_gate_pass_count", 0)
                            if count > last_count:
                                event("course_gate", count=count, gate_monotonic_s=race["last_gate_pass_t"])
                                print(f"Course gate {count}/{course_laps}", flush=True)
                                last_count = count
                            if count >= course_laps:
                                event("course_laps_completed", target=course_laps, race_timing=race, parking=parking)
                                course_finished = True
                                break
                        if bay_start and "--direct-competition-control" in args and bay_preview is None:
                            startup = payload.get("startup", {})
                            if (startup.get("status") == "locked" and startup.get("source") == "startup_classifier_parking"
                                    and startup.get("navigation_direction") in ("CLOCK", "COUNTER")
                                    and departure.get("state") not in (None, "", "idle")):
                                bay_preview = departure
                                event("live_bay_classified", startup=startup, departure=departure, stationary=stationary)
                        if (bay_start and departure.get("state") == "rolling_bay_exit"
                                and departure.get("reason") not in (None, "", "ok", bay_rejection)):
                            bay_rejection = departure["reason"]
                            event("bay_departure_unqualified", reason=bay_rejection, stationary=stationary)
                        if (bay_start and bay_preview is None and departure.get("state") == "rolling_bay_exit"
                                and departure.get("reason") == "ok" and departure.get("exit_lane_m") is not None):
                            bay_preview = departure
                            event("bay_departure_preview", lane_m=departure["exit_lane_m"], stationary=stationary)
                        if parking.get("state") == "parked":
                            parked = True
                            event("parked", parking=parking)
                            time.sleep(1.0)
                            break
                    except (OSError, ValueError):
                        pass
                time.sleep(0.10 if course_laps is not None and not stationary else 0.5)
            if not stationary and course_laps is not None and not course_finished:
                raise TimeoutError(f"Course attempt ended before the gate counted {course_laps} laps")
            if not stationary and course_laps is None and not parked:
                raise TimeoutError("Competition attempt ended before the parked state was observed")
            if stationary and bay_start and bay_preview is None:
                raise RuntimeError(f"No qualified onboard departure path from the parked pose ({bay_rejection or 'unavailable'})")
        finally:
            if not stationary:
                ownership.close()
            code = stop_owner(proc)
            event("runner_exited", returncode=code)
            if observer is not None:
                try:
                    observer.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    observer.terminate()
                    try:
                        observer.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        observer.kill()
                        observer.wait()
                event("timing_observer_exited", returncode=observer.returncode,
                      trace=(timing / "external-scheduling.json").is_file())
            if sampler is not None:
                try:
                    sampler.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    sampler.kill()
                    sampler.wait()
                event("cpu_probe_exited", returncode=sampler.returncode, trace=(timing/"task-cpu.json").is_file())
        if code != 0:
            raise RuntimeError(f"Competition runner cleanup exited with {code}")
    if stationary:
        reports = list((folder / "robot").glob("*/competition-estimator.json"))
        if not reports and "--lab-course-sensors-only" in args:
            reports = list((folder / "robot").glob("*/localization-owner.json"))
        if len(reports) != 1:
            raise RuntimeError("Stationary run did not produce its estimator report")
        report = json.loads(reports[0].read_text())
        accepted = sum(bool(row.get("accepted")) for row in report.get("scan_results", ()))
        event("stationary_estimator", accepted=accepted, pose=report.get("seed_pose_m_rad"))
        console = (folder / "competition-console.log").read_text()
        camera_started = "Camera color analyzer started" in console
        if accepted < 30 or camera_started == ("--no-camera-color" in args) or "Drive control disabled." not in console:
            raise RuntimeError("Stationary run did not qualify LiDAR, the requested camera mode and inhibited output")
        if "--direct-lidar" in args:
            source = json.loads(reports[0].with_name("lidar-source.json").read_text(encoding="utf-8"))
            event("stationary_direct_lidar", **source)
            if not source["callback_to_submit_ms"] or report["direct_transport"]["scan_drops"]:
                raise RuntimeError("Stationary run did not qualify the direct LiDAR input")
        if "--otos-acquisition-process" in args:
            shadow = report.get("control_odometry_shadow", {})
            transport = shadow.get("transport", ())
            lost = sum(b[0]-a[0]-1 for a,b in zip(transport, transport[1:]))
            event("stationary_otos_process", samples=len(transport), transport_drops=lost, error=shadow.get("error"))
            if len(transport) < 100 or lost or shadow.get("error"):
                raise RuntimeError("Stationary run did not qualify isolated OTOS acquisition")
        if steering_bench:
            timing = json.loads((folder / "steering-bench.json").read_text(encoding="utf-8"))
            if len(timing.get("blocks", ())) != 4 or any(block["qualified"] < .90*block["ticks"] for block in timing["blocks"]):
                raise RuntimeError("Stationary steering timing did not qualify")
            event("stationary_steering_timing", blocks=timing["blocks"])
        if "--motion-process" in args:
            timing = score_motion_rehearsal(folder)
            if terminal_control and not (timing["owner"]["terminal_supervisor"] and timing["owner"]["optical_pose_seen"]):
                raise RuntimeError("Stationary run did not exercise the foreground supervisor and optical veto")
            event("stationary_motion_timing", qualified=timing["qualified"], ticks=timing["ticks"],
                  cadence=timing["tick_ms"], source_to_writer=timing["read_to_memory_writer_ms"])
            if not timing["qualified"]:
                raise RuntimeError(f"Motion timing did not qualify. See {folder / 'motion-timing.json'}")
        return report


def onboard_west_witness(report):
    rows = report.get("otos_outputs", ())
    if len(rows) < 6 or report.get("error"):
        raise RuntimeError("Onboard west-home check lacks a healthy pose history")
    last = rows[-1][0]
    tail = [row for row in rows if 0 <= last - row[0] <= 0.75]
    if len(tail) < 6 or last - tail[0][0] < 0.50:
        raise RuntimeError("Onboard west-home check lacks a sustained rest window")
    fits = report.get("scan_results", ())
    if not any(fit.get("accepted") and -0.01 <= last - fit.get("measurement_t", fit["t"]) <= 0.30 for fit in fits):
        raise RuntimeError("Onboard west-home check lacks fresh LiDAR map support")
    for row in tail:
        t, x, y, yaw, vx, vy, yaw_rate = row[:7]
        if (not all(math.isfinite(v) for v in row[:7]) or not 0.240 <= x <= 0.420
                or not 0.465 <= y <= 0.535 or abs(math.degrees(yaw)) > 8
                or math.hypot(vx, vy) > 0.035 or abs(math.degrees(yaw_rate)) > 8):
            raise RuntimeError("Onboard pose did not settle in the west-home start window")
    if (any(not 0 < b[0] - a[0] <= 0.15 for a, b in zip(tail, tail[1:]))
            or max(math.hypot(row[1] - tail[-1][1], row[2] - tail[-1][2]) for row in tail) > 0.012):
        raise RuntimeError("Onboard west-home pose was unstable or intermittent")
    _, x, y, yaw, *_ = tail[-1]
    return dict(valid=True, stationary=True, source="onboard_lidar_otos_no_drive",
                position_mm=[1000*x, 1000*y], heading_deg=math.degrees(yaw),
                reference="rear_axle_midpoint", stationary_samples=len(tail))


def verify_onboard_west(folder, key, optical_url, event):
    check = folder / "west-home-check"
    check.mkdir()
    print("Checking west home using onboard LiDAR and OTOS with drive disabled.", flush=True)
    report = run_competition(competition_args(key, check / "robot", False, optical_url),
                             check, event, stationary=True)
    pose = onboard_west_witness(report)
    event("west_home_onboard_verified", pose=pose)
    return pose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--stationary", action="store_true")
    mode.add_argument("--run", action="store_true")
    mode.add_argument("--resume-west-home", action="store_true",
                      help="Verify the robot is already at west home and run without repeating the reset")
    parser.add_argument("--reset-install", type=Path, default=Path.home() / "carltron-west-reset-batch")
    parser.add_argument("--optical-url", default="http://127.0.0.1:8924")
    parser.add_argument("--recording-url", default="http://127.0.0.1:8917",
                        help="Loopback endpoint of the PC recorder forwarded to the Pi")
    parser.add_argument("--empty-field", action="store_true",
                        help="Match the declared-empty pilot by omitting unknown-section observation stops")
    parser.add_argument("--approach-mps", type=float, default=0.38,
                        help="Competition approach speed cap in m/s, excluding the separate reset")
    parser.add_argument("--speed-controller", choices=("baseline", "target-model"),
                        help="Competition route controller for the matched speed-tracking comparison")
    parser.add_argument("--cycles", type=int, default=1,
                        help="Number of individually recorded competition runs with automatic returns (--run)")
    parser.add_argument("--virtual-layout", choices=VIRTUAL_LAYOUTS,
                        help="Run all three laps with a fixed virtual sign layout on the clear lab field")
    parser.add_argument("--course-laps", type=int,
                        help="Use an on-course start and finish on the counted gate with the declared virtual layout")
    parser.add_argument("--course-direction", choices=("clock", "counter"), default="counter")
    parser.add_argument("--course-fast", action="store_true",
                        help="Use the calibrated faster rolling regulator and scale the locked-lap target")
    parser.add_argument("--course-sensors-only", action="store_true",
                        help="Record timing, LiDAR and OTOS with perception and video sinks disabled")
    parser.add_argument("--course-corner-study", choices=("stock", "short", "feedforward", "pace"), default="stock",
                        help="Select the localized top-left steering or speed comparison on the offset course")
    parser.add_argument("--course-stage", action="append", nargs=3, metavar=("LAYOUT", "MPS", "LAPS"),
                        help="Run a sequence of course batches from the previous stage's measured finish")
    parser.add_argument("--bay-start", action="store_true",
                        help="Start from the parked pose and merge into the first counterclockwise gate lane")
    parser.add_argument("--live-mission", action="store_true",
                        help="Classify the bay and driving direction onboard and discover physical signs during the run")
    parser.add_argument("--fast-steering", action="store_true", help="Use the fast fixed-route steering comparison arm")
    parser.add_argument("--record-control-odometry", action="store_true",
                        help="Record a passive comparison with the direct OTOS control pose")
    parser.add_argument("--motion-process", action="store_true", help="Use the complete isolated motion controller")
    parser.add_argument("--independent-localization", action="store_true", help="Use direct OTOS and posterior transport")
    parser.add_argument("--native-map-clock", action="store_true", help="Use original beam times in the map matcher")
    parser.add_argument("--direct-lidar", action="store_true", help="Receive native scans independently of camera and planning")
    parser.add_argument("--camera-overlap-sync", action="store_true", help="Flush the previous onboard recording chunk concurrently")
    parser.add_argument("--record-onboard-camera", action="store_true",
                        help="Save every native competition YUV frame in this run")
    parser.add_argument("--otos-acquisition-process", action="store_true",
                        help="Use and record the independent OTOS acquisition process")
    parser.add_argument("--otos-travel-fallback", action="store_true",
                        help="Use bounded OTOS travel during late LiDAR map corrections")
    parser.add_argument("--target-model-max-duty", type=float, default=.40,
                        help="Forward duty ceiling for the target-model speed controller")
    parser.add_argument("--steering-bench", action="store_true", help="Compare 75 and 100 Hz locally with drive disabled")
    parser.add_argument("--actuation-hz", type=float,
                        help="Scheduled steering and drive command rate. The servo PWM period is configured separately.")
    parser.add_argument("--no-deadman", action="store_true",
                        help="Start from the supervised foreground Pi terminal without holding W. Ctrl+C stops the batch.")
    args = parser.parse_args()
    stages = []
    if args.course_stage:
        if args.course_laps is not None or args.virtual_layout is not None or args.cycles != 1 or not args.run:
            parser.error("Course stages set their own layout, speed and lap count and require --run")
        for layout, speed, laps in args.course_stage:
            try:
                speed, laps = float(speed), int(laps)
            except ValueError:
                parser.error("Each course stage needs a numeric speed and integer lap count")
            if layout not in VIRTUAL_LAYOUTS or not .15 <= speed <= (1.50 if args.course_fast else 2.0) or not 3 <= laps <= 24:
                parser.error("Each course stage needs a known layout, a bounded speed and 3–24 laps")
            stages.append((layout, speed, laps))
        args.virtual_layout, args.approach_mps, args.course_laps = stages[0]
        args.cycles = len(stages)
    if args.course_fast and (args.course_laps is None or args.approach_mps > 1.50):
        parser.error("The calibrated fast regulator requires a course batch at or below 1.50 m/s")
    if args.course_sensors_only and (args.course_laps is None or args.record_onboard_camera):
        parser.error("Sensors-only requires a course batch without onboard camera recording")
    if args.course_corner_study != "stock" and not (
            args.course_sensors_only and args.virtual_layout == "offset" and args.course_direction == "counter"
            and args.approach_mps <= 1.35 and not stages):
        parser.error("The corner study requires a single sensor-only counterclockwise offset batch up to 1.35 m/s")
    if args.course_laps is not None:
        if (not 3 <= args.course_laps <= 24 or args.virtual_layout is None or args.bay_start or args.live_mission
                or args.resume_west_home or args.steering_bench or (args.run and not args.no_deadman)):
            parser.error("Course batches require 3–24 laps, a virtual layout and foreground supervision for driving")
        args.fast_steering = args.motion_process = args.independent_localization = True
        args.native_map_clock = args.direct_lidar = args.otos_travel_fallback = True
    if args.live_mission:
        if args.resume_west_home or args.virtual_layout is not None or args.empty_field or args.steering_bench:
            parser.error("--live-mission requires a bay start with normal onboard discovery")
        if args.run and not args.no_deadman:
            parser.error("--live-mission --run uses the foreground terminal supervisor (--no-deadman) and optical veto")
        args.bay_start = args.fast_steering = args.motion_process = args.independent_localization = True
        args.native_map_clock = args.direct_lidar = args.otos_travel_fallback = True
    if args.speed_controller is None:
        args.speed_controller = "target-model" if args.live_mission or args.course_laps is not None else "baseline"
    if args.actuation_hz is None:
        args.actuation_hz = 100.0 if args.live_mission or args.course_laps is not None else 75.0
    maximum_speed = 2.0 if args.course_laps is not None else .95
    if not 0.15 <= args.approach_mps <= maximum_speed:
        parser.error(f"--approach-mps must be between 0.15 and {maximum_speed}")
    if args.motion_process and (args.otos_acquisition_process or not args.fast_steering):
        parser.error("--motion-process requires --fast-steering and exclusive OTOS ownership")
    if args.independent_localization and not args.motion_process:
        parser.error("--independent-localization requires --motion-process")
    if args.native_map_clock and not args.independent_localization:
        parser.error("--native-map-clock requires --independent-localization")
    if args.direct_lidar and not args.native_map_clock:
        parser.error("--direct-lidar requires --native-map-clock")
    if args.camera_overlap_sync and not args.record_onboard_camera:
        parser.error("--camera-overlap-sync requires --record-onboard-camera")
    if args.cycles < 1 or (args.cycles != 1 and not args.run):
        parser.error("--cycles requires a positive count and --run for repeat attempts")
    if args.bay_start and (args.resume_west_home or (args.virtual_layout is None and not args.live_mission)):
        parser.error("--bay-start requires --run or --stationary with --virtual-layout or --live-mission")
    if args.steering_bench and not args.stationary:
        parser.error("--steering-bench requires --stationary")
    if args.otos_travel_fallback and not (args.fast_steering or args.steering_bench):
        parser.error("--otos-travel-fallback requires --fast-steering")
    if not 0 < args.target_model_max_duty <= 1:
        parser.error("--target-model-max-duty must be in (0, 1]")
    if not math.isfinite(args.actuation_hz) or not 1.0 <= args.actuation_hz <= 100.0:
        parser.error("--actuation-hz must be between 1 and 100")
    if args.no_deadman and (args.stationary or not sys.stdin.isatty()):
        parser.error("--no-deadman requires a driving mode in the foreground Pi terminal")
    if args.no_deadman and os.getpgrp() != os.tcgetpgrp(sys.stdin.fileno()):
        parser.error("--no-deadman requires the terminal's foreground process")

    def interrupt(*_signal):
        for signum in stop_signals:
            signal.signal(signum, signal.SIG_IGN)
        raise KeyboardInterrupt

    stop_signals = [signal.SIGINT, signal.SIGTERM]
    if hasattr(signal, "SIGHUP"):
        stop_signals.append(signal.SIGHUP)
    for signum in stop_signals:
        signal.signal(signum, interrupt)
    try:
        for cycle in range(1, args.cycles + 1):
            print(f"Cycle {cycle}/{args.cycles}", flush=True)
            if stages:
                settings = copy(args)
                settings.virtual_layout, settings.approach_mps, settings.course_laps = stages[cycle-1]
            else:
                settings = args
            run_attempt(settings, cycle)
    except KeyboardInterrupt:
        print("\nBatch stopped. Completed recordings remain available.", flush=True)
        return 130
    return 0


def require_full_recording_space(path, budget_s):
    # Measured full recording is about 27 MB/s. Include a chunk and the
    # writer's own free-space floor in the estimate before starting capture.
    required = 2 * 1024**3 + 30_000_000 * budget_s + 128 * 1024**2
    free = shutil.disk_usage(path).free
    if free < required:
        raise RuntimeError(f"Full onboard recording requires {required/1e9:.2f} GB free for a {budget_s} s attempt. "
                           f"The Pi has {free/1e9:.2f} GB free.")


def run_attempt(args, cycle):
    if args.record_onboard_camera:
        require_full_recording_space(ROOT, 35 if args.stationary else 120)
    phase = "stationary" if args.stationary else "course" if args.course_laps is not None else "live-bay" if args.live_mission else "west50"
    label = f'international-{phase}-{time.strftime("%Y%m%dT%H%M%S")}-{uuid.uuid4().hex[:5]}'
    folder = ROOT / "integration-runs" / label
    folder.mkdir(parents=True, exist_ok=False)
    print(f"Run evidence folder {folder}", flush=True)
    key = Path.home() / ".carltron-international-tracking.key"

    def event(kind, **detail):
        with (folder / "events.jsonl").open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(dict(kind=kind, monotonic_ns=time.monotonic_ns(), **detail)) + "\n")

    recording = TrackingClient(args.recording_url, key, event)
    live = TrackingClient(args.optical_url, key, event)
    try:
        start = stationary_witness(live, timeout=14.0 if args.bay_start else 8.0)
        start["source"] = "optical_motion_tracking"
    except TimeoutError as exc:
        if args.stationary or args.bay_start or args.course_laps is not None:
            raise
        event("optical_start_witness_unavailable", reason=str(exc))
        start = verify_onboard_west(folder, key, args.optical_url, event)
    x, y = start["position_mm"]
    if args.resume_west_home:
        if not west_home_pose(start):
            raise RuntimeError("Observed pose is outside west home. Use --run for a checked reset.")
        if start["source"] == "optical_motion_tracking":
            start = verify_onboard_west(folder, key, args.optical_url, event)
    if args.course_laps is not None:
        from steering_footprint import wall_and_island_clearance

        if min(wall_and_island_clearance(x / 1000, y / 1000, math.radians(start["heading_deg"]))) < .10:
            raise RuntimeError("The observed on-course start is too close to the wall or island")
    elif args.bay_start:
        if not bay_start_pose(start, live_mission=args.live_mission):
            raise RuntimeError("Rear axle and heading are outside the selected bay-start window")
    elif args.run and not west_home_pose(start):
        reset = args.reset_install.resolve(strict=True)
        command = [
            sys.executable, "-B", str(reset / "tools/measurement/parking_precision.py"),
            "--go", "--competition-parking", "--real-bay-cycles", "1", "--real-bay-lanes", "50",
            "--parking-travel-direction", "counter", "--parking-west-transfer-only",
            "--real-bay-approach-mps", ".30", "--geometry",
            str(reset / "tools/measurement/profiles/parking-precision-body-v2.json"),
            "--tracking-url", args.recording_url,
            "--tracking-live-url", args.optical_url,
            "--onboard-start-prior", *(str(v / 1000) for v in start["position_mm"]), str(start["heading_deg"]),
        ]
        if args.no_deadman:
            command.append("--west-transfer-auto-start")
        event("reset_started", x_y_mm=start["position_mm"], heading_deg=start["heading_deg"])
        proc = subprocess.Popen(command, cwd=reset)
        try:
            code = proc.wait()
        finally:
            code = stop_owner(proc)
            event("reset_runner_exited", returncode=code)
        if code:
            raise subprocess.CalledProcessError(code, command)
        event("reset_process_succeeded")
        try:
            start = stationary_witness(live, timeout=8.0)
            start["source"] = "optical_motion_tracking"
        except TimeoutError as exc:
            event("optical_reset_witness_unavailable", reason=str(exc))
            start = verify_onboard_west(folder, key, args.optical_url, event)
        if not west_home_pose(start):
            raise RuntimeError("Automatic transfer finished outside the west-home start window")
        event("reset_completed", pose=start)
    elif args.stationary and not (200 <= x <= 2130 and 65 <= y <= 860 and abs(start["heading_deg"]) <= 45):
        raise RuntimeError("The no-drive check expects the lower lane or bay facing generally east")
    prior = ((x / 1000, y / 1000, start["heading_deg"])
             if (args.stationary and not args.bay_start) or args.course_laps is not None else None)
    if not args.course_sensors_only:
        for _ in range(8):
            recording.request("/clock")
            time.sleep(0.03)
    try:
        session = None
        if not args.course_sensors_only:
            session = recording.start(label)
            if not session.get("active") or not session.get("segments"):
                raise RuntimeError("Both camera files must be ready before launching the runner")
        event("recording_started", session=session, witness=start, empty_field=args.empty_field,
              approach_mps=args.approach_mps, speed_controller=args.speed_controller,
              batch_cycle=cycle, batch_cycles=args.cycles, virtual_layout=args.virtual_layout, bay_start=args.bay_start,
              live_mission=args.live_mission,
              fast_steering=args.fast_steering, steering_bench=args.steering_bench,
              otos_travel_fallback=args.otos_travel_fallback, target_model_max_duty=args.target_model_max_duty,
              record_control_odometry=args.record_control_odometry or args.otos_acquisition_process,
              otos_acquisition_process=args.otos_acquisition_process, motion_process=args.motion_process,
              actuation_hz=args.actuation_hz, record_onboard_camera=args.record_onboard_camera,
              independent_localization=args.independent_localization, camera_overlap_sync=args.camera_overlap_sync,
              native_map_clock=args.native_map_clock, direct_lidar=args.direct_lidar,
              course_laps=args.course_laps, course_direction=args.course_direction, course_fast=args.course_fast,
              course_sensors_only=args.course_sensors_only, course_corner_study=args.course_corner_study)
        run_competition(competition_args(key, folder / "robot", not args.stationary, args.optical_url,
                                        stationary_prior=prior, empty_field=args.empty_field,
                                        approach_mps=args.approach_mps, speed_controller=args.speed_controller,
                                        virtual_layout=args.virtual_layout, bay_start=args.bay_start, live_mission=args.live_mission,
                                        fast_steering=args.fast_steering, steering_bench=args.steering_bench,
                                        otos_travel_fallback=args.otos_travel_fallback,
                                        record_control_odometry=args.record_control_odometry,
                                        otos_acquisition_process=args.otos_acquisition_process, motion_process=args.motion_process,
                                        target_model_max_duty=args.target_model_max_duty,
                                        record_onboard_camera=args.record_onboard_camera,
                                        independent_localization=args.independent_localization, camera_overlap_sync=args.camera_overlap_sync,
                                        native_map_clock=args.native_map_clock, direct_lidar=args.direct_lidar,
                                        actuation_hz=args.actuation_hz, course_laps=args.course_laps,
                                        course_direction=args.course_direction, course_fast=args.course_fast,
                                        course_sensors_only=args.course_sensors_only, course_corner_study=args.course_corner_study),
                        folder, event, stationary=args.stationary,
                        terminal_control=args.no_deadman or (args.stationary and args.motion_process
                                                            and (args.bay_start or args.course_laps is not None)),
                        bay_start=args.bay_start, steering_bench=args.steering_bench, course_laps=args.course_laps)
    finally:
        if recording.session_id:
            event("recording_close_started")
            try:
                close = recording.close(retry_for_s=100.0)
            except Exception as exc:
                event("recording_close_failed", error=f"{type(exc).__name__}: {exc}")
                raise
            event("recording_finalized", result=close)
        elif args.course_sensors_only:
            event("recording_finalized", result=dict(recording_finalized=False,
                  sensor_capture_index=(folder / "acquisition_index.json").is_file()))


if __name__ == "__main__":
    raise SystemExit(main())
