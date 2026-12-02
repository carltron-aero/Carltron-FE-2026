"""Run a trusted local competition sensor recording at original speed with memory-only outputs."""
import argparse
from collections import Counter
from bisect import bisect_right
from contextlib import ExitStack
import csv
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
CAPTURE_GAP_LIMIT_MS = {"otos": 60., "lidar_ros": 170.}


def load_capture(folder):
    index = json.loads((folder / "acquisition_index.json").read_text())
    streams = {"otos": [], "lidar_ros": []}
    loaded = set()
    for chunk in index["chunks"]:
        name = Path(chunk["path"]).name
        if not name.startswith("acquisition_") or not name.endswith(".npz") or name in loaded:
            raise ValueError("Invalid or duplicate acquisition chunk: " + name)
        loaded.add(name)
        # Native competition chunks contain Python object arrays. Only use our own captures.
        with np.load(folder / name, allow_pickle=True) as archive:
            frames = archive["frames"]
            if len(frames) != chunk["frames"]:
                raise ValueError("Frame count mismatch in " + name)
            for row in frames:
                stream = streams[row["stream"]]
                if not np.isfinite(row["received_t"]) or stream and row["received_t"] <= stream[-1]["received_t"]:
                    raise ValueError("Non-monotonic input in " + name)
                stream.append(row)
    if not all(streams.values()) or sum(map(len, streams.values())) != index["written_frames"]:
        raise ValueError("Missing sensor input or inconsistent index")
    return streams, index["dropped_frames"]


def stats(samples):
    if not samples:
        return {}
    return dict(zip(("median", "p95", "p99", "max"), np.percentile(samples, (50, 95, 99, 100)).tolist()))


def recorded_mission_options(metadata, exercise_live_discovery=False):
    fields = ("empty_field", "approach_mps", "speed_controller", "virtual_layout", "bay_start", "live_mission",
              "fast_steering", "otos_travel_fallback", "target_model_max_duty", "actuation_hz", "record_control_odometry")
    options = {key: metadata[key] for key in fields if key in metadata}
    if exercise_live_discovery:
        if not options.get("bay_start") or options.get("virtual_layout") is None or options.get("live_mission"):
            raise ValueError("The live-discovery comparison needs an originally preloaded bay departure")
        options.update(live_mission=True, virtual_layout=None, empty_field=False)
    return options


def open_replay_args(folder, output):
    """Keep the observed Open profile and drop the field-only launcher inputs."""
    manifest = next((folder/'robot').glob('20*/run_manifest.json'))
    original = iter(json.loads(manifest.read_text())['argv'])
    values = {'--lab-open-campaign', '--deadman-source', '--log-root',
              '--drive-debug-log', '--integration-native-capture'}
    switches = {'--lab-maintained-enable', '--enable-drive-control'}
    argv = []
    for token in original:
        if token in values:
            next(original)
        elif token not in switches:
            argv.append(token)
    return [*argv, '--no-drive-control', '--deadman-source', 'web',
            '--log-root', str(output/'robot'), '--integration-native-capture', str(output/'acquisition.npz')]


def steering_metrics(rows):
    from competition_integration_run import steering_receipt_latencies
    times = [float(r["t"]) for r in rows]
    if len(times) < 2:
        return {}
    requested, ages, _ = steering_receipt_latencies(rows, times[0])
    return dict(tick_interval_ms=stats((1000*np.diff(times)).tolist()),
                min_ticks_in_one_second=min((bisect_right(times,t+1)-bisect_right(times,t)
                    for t in times if t+1 <= times[-1]), default=None),
                changed_fast_requests=requested, matched_receipts=len(ages), read_to_writer_ms=stats(ages))


def mission_metrics(rows, sensor_stamps):
    """Score from the first permitted propulsion request through the first parked tick."""
    first = next((i for i,r in enumerate(rows) if r["actuation_allowed"] == "1" and
                  abs(float(r["target_mps"] or 0)) > 0), None)
    if first is None:
        return {"started": False, "parked": False}
    last = next((i for i in range(first, len(rows)) if rows[i]["reason"] == "parked"), len(rows)-1)
    active = rows[first:last+1]
    intervals = [float(b["t"])-float(a["t"]) for a,b in zip(active, active[1:])]
    seconds_by_reason = Counter()
    episodes = Counter()
    prev = None
    for row, dt in zip(active, intervals):
        reason = row["reason"]
        seconds_by_reason[reason] += dt
        if reason != prev:
            episodes[reason] += 1
        prev = reason
    extra_age = []
    source_age = []
    for row in active:
        if row["steering_tracking"] != "fast" or not row["steering_tracking_source_t"]:
            continue
        used = float(row["steering_tracking_source_t"])
        # Use the decision instant after pose sampling, before writer service.
        # This includes a sample arriving during computation at that boundary.
        when = float(row["steering_tracking_motion_sampled_s"] or row["fetched_t"])
        index = bisect_right(sensor_stamps, when)-1
        if index >= 0:
            source_age.append(1000*(when-sensor_stamps[index]))
            extra_age.append(1000*(sensor_stamps[index]-used))
    return dict(started=True, parked=rows[last]["reason"] == "parked",
                active_s=sum(intervals), seconds_by_reason=dict(seconds_by_reason),
                episodes_by_reason=dict(episodes), fast_samples=len(extra_age),
                newest_recorded_source_age_ms=stats(source_age), used_behind_newest_recorded_ms=stats(extra_age))


class RecordedOtos:
    def __init__(self, rows, output, parent_timing):
        ctx = mp.get_context("spawn")
        self.rows, self.output = rows, output
        self.shift = ctx.RawValue("d")
        self.ready, self.go, self.done = (ctx.Event() for _ in range(3))
        self.parent_timing = parent_timing
        self.parent_index = 0

    def wait_for_parent(self, stamp):
        if self.parent_timing:
            shift = self.shift.value
            while self.rows[self.parent_index]["received_t"]+shift < stamp-1e-7:
                self.parent_index += 1
            row = self.rows[self.parent_index]
            if abs(row["received_t"]+shift-stamp) > 1e-7:
                raise ValueError("Unexpected OTOS timestamp at parent handoff")
            self.parent_index += 1
            target = row["diagnostic_capture_t"] + shift
            remaining = target - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)

    def feed(self, reader):
        from robot_core import Pose
        self.ready.set()
        while not self.go.wait(.05):
            if reader.stop_event.is_set():
                return
        lateness = []
        shift = self.shift.value
        try:
            for row in self.rows:
                stamp = row["received_t"] + shift
                if reader.stop_event.wait(max(0., stamp-time.monotonic())):
                    break
                lateness.append((time.monotonic()-stamp)*1000)
                begin = row["started_t"] + shift
                pose = Pose(stamp, *row["position_m_deg"], *row["velocity_mps_dps"],
                            read_started_s=begin, read_completed_s=stamp)
                acc = row["acceleration"]
                acc = None if acc is None else SimpleNamespace(x=acc[0], y=acc[1], h=acc[2])
                status_t = row["status_t"]
                reader.pending_otos_status |= row.get("dropped_status_bits", 0)
                reader._consume_sample(pose, begin, acc, row["status"], None if status_t is None else status_t+shift)
        finally:
            self.output.write_text(json.dumps(dict(samples=len(lateness), release_lateness_ms=stats(lateness))))
        self.done.set()
        reader.stop_event.wait()


def release_direct_scans(bus, frames, clock, ready, report, loss=None):
    from collections import deque
    import gc
    from robot_core.lidar_source_process import submit_native_scan

    timings = dict(invalid_timestamp=0, midpoint_to_callback_ms=deque(maxlen=30000),
                   callback_to_submit_ms=deque(maxlen=30000))
    gc.collect()
    gc.freeze()
    ready.set()
    shift = clock.recv()
    clock.close()
    withheld = 0
    for row in frames:
        deadline = shift + row["received_t"]
        time.sleep(max(0., deadline - time.monotonic()))
        if loss is not None and loss[0] <= row["received_t"] < loss[1]:
            withheld += 1
            continue
        packet = SimpleNamespace(**{name: row[name] for name in ("ranges", "time_increment",
            "angle_min", "angle_increment", "range_min", "range_max", "ros_now_s")})
        packet.header_stamp_s = row["header_stamp_ns"] * 1e-9
        # Reproduce the acquisition clock separately from the replay reader's wake-up time.
        submit_native_scan(bus, packet, deadline, timings)
    bus.events.close()
    bus.events.join_thread()
    report.write_text(json.dumps(dict(submitted=len(timings["callback_to_submit_ms"]),
                                      invalid_timestamp=timings["invalid_timestamp"], withheld=withheld,
                                      loss_window_s=[t + shift for t in loss] if loss else None)), encoding="utf-8")


def poll_mission(port, endpoint, done, output):
    import urllib.request
    requests = failures = total_bytes = 0
    parked = False
    while not done.is_set():
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/{endpoint}", timeout=1.) as response:
                data = response.readline().removeprefix(b"data: ")
            payload = json.loads(data)
            requests += 1
            total_bytes += len(data)
            if payload.get("smart_parking", {}).get("state") == "parked":
                parked = True
                break
        except (OSError, ValueError):
            failures += 1
        done.wait(.5)
    output.write_text(json.dumps(dict(endpoint=endpoint, requests=requests, errors=failures,
                                      bytes_received=total_bytes, parked=parked)))


def stop_replay_source(child):
    if child.is_alive():
        child.terminate()
        child.join(2)


def replay(folder, output, seconds, camera, parent_timing, camera_from_replay=None, actuation_hz=None,
           independent_localization=False, camera_overlap_sync=False, native_map_clock=False, direct_lidar=False,
           authority_trial=None, notified_map_worker=False, localization_cpu=None, field_authority_probe=None,
           snapshot_pause_s=None, direct_safety=False, fast_map_results=False, fault_suite=False,
           exercise_live_discovery=False, separate_mission=False, open_tape=False, open_trial=None):
    from competition_integration_run import competition_args, require_full_recording_space
    sys.path.insert(0, str(ROOT / "src/tests"))
    import perception_web_test as runner
    from robot_core.motion_process import CompetitionMotion
    from robot_core import LidarScanInput
    recorded_camera = folder / "onboard-camera"
    original_shift = 0.
    if camera_from_replay:
        other = json.loads((camera_from_replay / "replay.json").read_text())
        if other["source"] != folder.name or other["onboard_camera"] != "live stationary camera load":
            raise ValueError("Camera load recording belongs to a different replay")
        recorded_camera = camera_from_replay / "onboard-camera"
        original_shift = other["shift_s"]
    use_recorded_camera = not camera and recorded_camera.is_dir()
    streams, drops = load_capture(folder)
    if open_trial is not None and not open_tape:
        raise ValueError('Selecting a campaign trial requires --open-tape')
    if open_tape:
        metadata = {}
        independent_localization = native_map_clock = direct_lidar = fast_map_results = direct_safety = True
        field_authority_probe = field_authority_probe or "process"
        with (folder/"campaign-events.jsonl").open() as fp:
            events = list(map(json.loads, fp))
        trial_started = next((row for row in events if row['kind'] == 'trial_started'
                              and (open_trial is None or row['index'] == open_trial)), None)
        if trial_started is None:
            raise ValueError('The requested Open campaign trial has no recorded start')
        trigger = trial_started["trigger_t"]
    else:
        with (folder / "events.jsonl").open() as fp:
            metadata = next(row for row in map(json.loads, fp) if row["kind"] == "recording_started")
        with next(folder.glob("robot/20*/drive_debug.csv")).open() as fp:
            trigger = next(float(row["competition_trigger_t"]) for row in csv.DictReader(fp)
                           if float(row.get("competition_trigger_t") or 0) > 0)
    options = recorded_mission_options(metadata, exercise_live_discovery)
    live_mission = options.get("live_mission", False)
    if live_mission:
        if camera_from_replay or not (recorded_camera / "completion.json").is_file():
            raise ValueError("A live-discovery replay needs its own finalized field camera frames")
        use_recorded_camera = True
        independent_localization = native_map_clock = direct_lidar = fast_map_results = direct_safety = True
        field_authority_probe = field_authority_probe or "notified"
    if open_tape:
        # A campaign may have repositioned before this start. Begin just
        # before the recorded trigger, with the robot already in this box.
        streams = {key: [r for r in rows if r['received_t'] >= trigger-.8] for key, rows in streams.items()}
    start = min(trigger, *(rows[0]["received_t"] for rows in streams.values()))
    if seconds is not None:
        streams = {key: [r for r in rows if r["received_t"] <= start+seconds] for key, rows in streams.items()}
    if not all(streams.values()):
        raise ValueError("Requested interval has no paired sensor coverage")
    if camera:
        # Camera startup and shutdown also run with the full encoder active.
        length = max(rows[-1]["received_t"] for rows in streams.values()) - start
        require_full_recording_space(next(p for p in output.parents if p.is_dir()), math.ceil(length + 15))
    output.mkdir(parents=True, exist_ok=False)
    # This always evaluates the isolated candidate, including on older baseline recordings.
    options.update(motion_process=True, fast_steering=True, record_onboard_camera=camera)
    if actuation_hz is not None:
        options["actuation_hz"] = actuation_hz
    argv = open_replay_args(folder, output) if open_tape else competition_args("", output / "robot", False, "", **options)
    if open_tape and actuation_hz is not None:
        argv.extend(("--drive-control-rate", str(actuation_hz)))
    if "--no-competition-start-gate" in argv:
        argv.remove("--no-competition-start-gate")
    if not camera and not use_recorded_camera:
        argv.append("--no-camera-color")
    args = runner.parse_args(argv, memory_only_replay=True)
    args.direct_lidar = direct_lidar
    if notified_map_worker and not independent_localization:
        raise ValueError("Notified map transport requires independent replay localization")
    args._replay_map_transport = bool(notified_map_worker)
    if fast_map_results and (not direct_lidar or notified_map_worker):
        raise ValueError("The result fast path needs direct LiDAR and the normal map request queue")
    if (direct_safety or fault_suite) and field_authority_probe is None:
        raise ValueError("Direct safety and field fault exercises need the field authority probe")
    if fault_suite and (not direct_lidar or snapshot_pause_s is not None):
        raise ValueError("The field fault suite needs direct LiDAR and runs its own snapshot loss")
    args._replay_fast_results = fast_map_results
    if localization_cpu is not None and not independent_localization:
        raise ValueError("Separate CPU placement requires independent replay localization")
    args._replay_localization_cpu = localization_cpu
    trial = None
    if authority_trial is not None or field_authority_probe is not None:
        if not independent_localization:
            raise ValueError("Authority trial requires the independent replay estimator")
        from competition_authority_trials import Trial
        command_log = folder/'drive_commands.csv' if open_tape else next(folder.glob("robot/20*/drive_debug_commands.csv"))
        with command_log.open() as stream:
            first_drive = next((float(row["t"]) for row in csv.DictReader(stream)
                                if float(row["t"]) >= trigger and row["actuation_allowed"] == "1"
                                and abs(float(row["target_mps"] or 0)) > 0), None)
        if first_drive is None and (authority_trial is not None or fault_suite):
            raise ValueError("The requested fault schedule requires a recorded departure")
        timing_origin = "first_drive" if first_drive is not None else "recorded_start"
        if first_drive is None:
            first_drive = trigger
        args._replay_authority = trial = Trial(authority_trial or "process", output/"fault-injections.json",
                                              field=field_authority_probe is not None,
                                              probe=field_authority_probe is not None,
                                              notify=field_authority_probe == "notified", direct=direct_safety,
                                              poll=direct_safety or live_mission or open_tape)
    args.camera_overlap_sync = camera_overlap_sync
    if camera_overlap_sync and not camera:
        raise ValueError("Camera flush comparison requires an active camera recording")
    if native_map_clock and not independent_localization:
        raise ValueError("Native map clock comparison requires the independent estimator")
    if direct_lidar and not native_map_clock:
        raise ValueError("Direct LiDAR replay requires the native map clock")
    if snapshot_pause_s is not None and (field_authority_probe is None or snapshot_pause_s < 5):
        raise ValueError("Snapshot fault injection requires the field probe and a replay offset of at least 5 s")
    if args.enable_drive_control or args.external_optical_url:
        raise ValueError("Replay requires memory-only outputs and onboard navigation")
    if separate_mission and (trial is None or not trial.direct or not args.lab_virtual_obstacles):
        raise ValueError("Separate mission requires the direct-safety probe and a preloaded layout")
    sys.setswitchinterval(.0005)
    lateness = []
    open_decisions = []
    source = RecordedOtos(streams["otos"], output / "otos-release.json", parent_timing)
    with ExitStack() as resources:
        analyzer = None
        if use_recorded_camera:
            from functools import partial
            from competition_camera_replay import RecordedCamera
            from robot_core.perception import CameraColorAnalyzer
            image_args = args
            if camera:
                # Record the parked camera as a load. Only historical pixels belong to the historical sign.
                live_recorder = CameraColorAnalyzer(args)
                resources.callback(live_recorder.close)
                image_args = SimpleNamespace(**{**vars(args), "onboard_camera_recording": ""})
            analyzer = CameraColorAnalyzer(image_args, camera_factory=partial(RecordedCamera, recorded_camera, original_shift))
            if not analyzer.enabled:
                raise ValueError("Recorded camera failed to open: " + analyzer.reason)
        perception = runner.RobotPerception(args, color_analyzer=analyzer)
        if open_tape:
            refresh = perception._refresh_control_runtime_payload

            def record_open_decision(navigation, command, now):
                route = navigation.get('free_race_inner_route') or {}
                turn = route.get('upcoming_turn') or {}
                section = turn.get('section')
                if section:
                    decision = dict(section=section, frozen=bool(turn.get('frozen')), slow=bool(turn.get('slow')),
                                    brake=bool(turn.get('layout_brake')), classification=turn.get('classification'),
                                    lane=route['applied_sections'][section]['lane_name'], locked=bool(route.get('locked')))
                    if not open_decisions or decision != open_decisions[-1]['decision']:
                        open_decisions.append(dict(t=now, decision=decision))
                return refresh(navigation, command, now)

            perception._refresh_control_runtime_payload = record_open_decision
        resources.callback(perception.close)
        if trial is not None:
            trial.attach(perception)
        if independent_localization:
            from robot_core.localization_process import enable_independent_estimator
            enable_independent_estimator(perception, output / "localization-owner.json", native_map_clock=native_map_clock)
        native = runner.LidarDeskewDiagnosticRecorder(SimpleNamespace(
            lidar_deskew_diagnostic_log=args.integration_native_capture, lidar_deskew_diagnostic_rate_hz=0.,
            lidar_deskew_diagnostic_max_queue=512, lidar_deskew_diagnostic_chunk_size=128), compressed=True)
        resources.callback(native.close)
        pipe, writer = os.pipe()
        for fd in (pipe, writer):
            resources.callback(os.close, fd)
        os.set_blocking(pipe, False)
        perception.shared.terminal_control_fd = pipe
        dispatch = runner.ScanDispatch(args, perception, native)
        resources.callback(dispatch.stop_scan_worker)
        logger = runner.DriveControlThread(args, perception)
        motion = CompetitionMotion(args, perception, logger, native, None, replay=source)
        if separate_mission:
            from robot_core.mission_process import ReplayMissionProcess
            planner = ReplayMissionProcess(perception, motion, trial, output)
        else:
            planner = runner.ControlPreviewThread(args, perception)
        planner.start()
        resources.callback(planner.stop)
        motion.start()
        resources.callback(motion.stop)
        if not source.ready.wait(12):
            raise RuntimeError("Recorded motion source did not become ready")
        if direct_lidar:
            import gc
            estimator = perception.competition_estimator
            estimator.direct_scan_input = True
            context = mp.get_context("spawn")
            receiver, sender = context.Pipe(duplex=False)
            resources.callback(sender.close)
            ready = context.Event()
            loss = (first_drive + 17.5, first_drive + 18.05) if fault_suite else None
            direct = context.Process(target=release_direct_scans,
                args=(estimator.bus, streams["lidar_ros"], receiver, ready, output/"direct-source.json", loss))
            direct.start()
            receiver.close()
            resources.callback(stop_replay_source, direct)
            if not ready.wait(12) or not direct.is_alive():
                raise RuntimeError("Recorded direct LiDAR source did not become ready")
            gc.collect()
            gc.freeze()
        # Include camera preroll in the shared clock. Loading old startup images
        # at the first LiDAR timestamp would make dozens of frames immediately late.
        earliest = min(start, analyzer.mgr.recording_start) if analyzer else start
        shift = time.monotonic() + .15 - earliest
        timing_dir = os.environ.get("CARLTRON_TIMING_DIR")
        if timing_dir and field_authority_probe is not None:
            clock = Path(timing_dir) / "replay-clock.json"
            temporary = clock.with_suffix(".partial")
            temporary.write_text(json.dumps(dict(first_drive_s=first_drive+shift, origin=timing_origin, physical_outputs=False)),
                                 encoding="utf-8")
            temporary.replace(clock)
        if authority_trial is not None or fault_suite:
            recorder_pid = None
            if separate_mission and fault_suite and camera:
                recorder = live_recorder if use_recorded_camera else perception.color_analyzer
                recorder_pid, = recorder.frame_recorder.worker_pids
            resources.callback(trial.inject(shift+first_drive,args.drive_control_command_timeout_s,
                                            exercise_source=fault_suite, recorder_pid=recorder_pid))
        if snapshot_pause_s is not None:
            resources.callback(trial.inject_snapshot_pause(shift+start+snapshot_pause_s))
        source.shift.value = shift
        source.go.set()
        if direct_lidar:
            sender.send(shift)
        if analyzer is not None:
            analyzer.mgr.start_replay(shift, None if seconds is None else start+seconds)
        endpoint = os.environ.get("CARLTRON_REPLAY_SUPERVISOR")
        if endpoint:
            if endpoint not in ("events", "mission-status"):
                raise ValueError("Unknown replay supervisor endpoint")
            server = runner.ThreadingHTTPServer(("127.0.0.1", 0), runner.make_handler(perception,args))
            resources.callback(server.server_close)
            threading.Thread(target=server.serve_forever, daemon=True).start()
            resources.callback(server.shutdown)
            done = mp.get_context("spawn").Event()
            monitor = mp.get_context("spawn").Process(target=poll_mission,
                args=(server.server_port, endpoint, done, output/"supervisor.json"))
            monitor.start()
            resources.callback(monitor.join, 3)
            resources.callback(done.set)
        triggered = False
        for row in streams["lidar_ros"]:
            stamp = shift + row["received_t"]
            if not triggered and stamp >= shift+trigger:
                time.sleep(max(0., shift+trigger-time.monotonic()))
                perception.shared.update_drive_deadman(dict(active=True, visible=True, focused=True,
                    client_id="recorded_start"), now=shift+trigger)
                triggered = True
            time.sleep(max(0., stamp-time.monotonic()))
            lateness.append(1000*(time.monotonic()-stamp))
            packet = LidarScanInput(ranges=tuple(map(float, row["ranges"])), receive_t=stamp,
                header_stamp_s=row["header_stamp_ns"]*1e-9, ros_now_s=row["ros_now_s"],
                **{k: row[k] for k in ("angle_min","angle_increment","range_min","range_max","scan_time","time_increment")})
            native.submit(dict(row, received_t=stamp, diagnostic_capture_t=time.monotonic()))
            dispatch.dispatch_packet(packet)
            if motion.failed() or separate_mission and planner.errors:
                raise RuntimeError("Replay motion or mission owner stopped")
        if direct_lidar:
            direct.join(5)
            if direct.exitcode != 0:
                raise RuntimeError("Recorded direct LiDAR source did not drain")
        tail = max(0., shift+streams["otos"][-1]["received_t"]-time.monotonic())
        if not source.done.wait(tail+2):
            raise RuntimeError("Recorded OTOS stream did not finish")
        if analyzer is not None and not analyzer.mgr.done.wait(30):
            raise RuntimeError("Recorded camera did not finish its declared interval")
    with next(output.glob("robot/20*/drive_debug_commands.csv")).open() as fp:
        rows = list(csv.DictReader(fp))
    estimator = json.loads(next(output.glob("robot/20*/competition-estimator.json")).read_text())
    camera_quality = None
    if camera:
        camera_quality = json.loads((output / "onboard-camera/capture-quality.json").read_text())
    result = dict(source=folder.name, source_recorder_drops=drops, physical_outputs=False,
        mission_input=("open_discovery" if open_tape else "live_discovery" if live_mission else
                       "preloaded_layout" if options.get("virtual_layout") is not None else "resumed_parking"),
        original_virtual_layout=metadata.get("virtual_layout"), counterfactual_live_discovery=exercise_live_discovery,
        sign_image_source=("original_field_recording" if live_mission else None),
        independent_localization=independent_localization, direct_transport=estimator.get("direct_transport"),
        field_authority_probe=field_authority_probe, direct_safety=direct_safety,
        fast_map_results=fast_map_results, fault_suite=fault_suite, separate_mission=separate_mission,
        camera_overlap_sync=camera_overlap_sync, native_map_clock=native_map_clock,
        recorded_parent_handoff=parent_timing, actuation_hz=args.drive_control_rate,
        onboard_camera=("live stationary camera load" if camera else "recorded stationary load frames" if camera_from_replay
                        else "recorded competition camera" if analyzer else "absent"),
        replay_camera_frames=analyzer.mgr.released if analyzer else None,
        replay_camera_lateness_ms=stats(analyzer.mgr.lateness_ms) if analyzer else None,
        replay_camera_error=analyzer.mgr.capture_error if analyzer else None,
        camera_quality=camera_quality, shift_s=shift, duration_s=stamp-shift-start,
        lidar_scans=len(lateness), lidar_release_lateness_ms=stats(lateness),
        otos=json.loads(source.output.read_text()), bulk_superseded=dispatch.skipped_bulk_scans,
        bulk_errors=dispatch.bulk_errors, planner_errors=planner.errors, control_ticks=len(rows), steering=steering_metrics(rows),
        mission=mission_metrics(rows, [shift+r["received_t"] for r in streams["otos"] if r["admitted_to_control"]]),
        reasons=dict(Counter(row.get("cmd_reason", row.get("reason", "")) for row in rows)),
        estimator_error=estimator.get("error") or estimator.get("startup_error"),
        estimator_outputs=len(estimator.get("otos_outputs", [])),
        estimator_input_drops=estimator.get("input_queue_dropped"), expired_otos=estimator.get("expired_otos"),
        accepted_maps=sum(bool(s.get("accepted")) for s in estimator.get("scan_results", [])),
        planar_filter_backend=estimator.get('planar_filter_backend'))
    if open_tape:
        from robot_core.open_layout import SECTIONS
        result['open'] = dict(case=trial_started['case'], trial=trial_started['index'],
                              expected=dict(zip(SECTIONS, ('close' if value == .60 else 'far'
                                                          for value in trial_started['relative_widths']), strict=True)),
                              decisions=[dict(offset_s=row['t']-shift-trigger, decision=row['decision'])
                                         for row in open_decisions],
                              discovery=estimator.get('native_open_discovery'),
                              native_finish=any(r['reason']=='free_race_done' for r in rows))
    (output / "replay.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result), flush=True)
    if (result["estimator_error"] or not result["estimator_outputs"] or not result["accepted_maps"] or
            not rows or dispatch.bulk_errors or planner.errors or not triggered or result["otos"]["samples"] != len(streams["otos"])
            or analyzer is not None and (analyzer.mgr.capture_error or not analyzer.mgr.released)
            or camera_quality is not None and not camera_quality["complete_observation_capture"]
            or independent_localization and (not result["direct_transport"]
                or result["mission"]["started"] and not result["direct_transport"]["published_motion_anchors"] or any(
                result["direct_transport"][key] for key in ("otos_drops", "scan_drops")))):
        raise RuntimeError("Incomplete sensor replay; see replay.json")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=float, help="Limit to the first seconds of the recording")
    parser.add_argument("--exercise-live-discovery", action="store_true",
                        help="Compare live onboard decisions on a preloaded bay recording using that drive's own images")
    parser.add_argument("--actuation-hz", type=float, help="Compare a controller rate against the recorded setting")
    parser.add_argument("--independent-localization", action="store_true",
                        help="Give the filter its own process and direct OTOS and control channels")
    parser.add_argument("--camera-overlap-sync", action="store_true",
                        help="Flush one completed video chunk while writing the next")
    parser.add_argument("--native-map-clock", action="store_true",
                        help="Use original ROS beam times for the map fit, as in the parking campaign")
    parser.add_argument("--direct-lidar", action="store_true", help="Play native scans from a separate sender")
    authority = parser.add_mutually_exclusive_group()
    authority.add_argument("--authority-trial", choices=("process", "local"),
                        help="Run the motor-inhibited planner and stop fault trial")
    authority.add_argument("--field-authority-probe", choices=("process", "notified"),
                           help="Measure the field-build lease with motor outputs inhibited")
    parser.add_argument("--snapshot-pause-s", type=float,
                        help="Pause only the replay safety input for 130 ms at this tape offset")
    parser.add_argument("--notified-map-worker", action="store_true", help="Compare notified map IPC in replay")
    parser.add_argument("--direct-safety", action="store_true", help="Read timestamped owner updates in the inhibited trial")
    parser.add_argument("--fast-map-results", action="store_true", help="Deliver finished fits to the filter ahead of routine input")
    parser.add_argument("--field-fault-suite", action="store_true", help="Exercise source loss, LiDAR outage, planner stall and stop")
    parser.add_argument("--separate-mission", action="store_true",
                        help="Run the preloaded competition mission in its own process with memory outputs")
    parser.add_argument("--localization-cpu",type=int,help="Reserve a CPU for the replay filter and map worker")
    cameras = parser.add_mutually_exclusive_group()
    cameras.add_argument("--live-camera-load", action="store_true",
                        help="Record today's stationary competition camera at full stream resolution")
    cameras.add_argument("--camera-from-replay", type=Path,
                         help="Use stationary load images previously captured while replaying this same run")
    parser.add_argument("--recorded-parent-handoff", action="store_true",
                        help="Also reproduce the minimum measured OTOS delay before parent estimator intake")
    parser.add_argument("--open-tape", action="store_true", help="Replay one saved Open campaign trial on memory outputs")
    parser.add_argument('--open-trial', type=int, help='Select a recorded campaign trial by its zero-based index')
    cli = parser.parse_args()
    replay(cli.recording, cli.output, cli.seconds, cli.live_camera_load, cli.recorded_parent_handoff,
           cli.camera_from_replay, cli.actuation_hz, cli.independent_localization, cli.camera_overlap_sync,
           cli.native_map_clock, cli.direct_lidar, cli.authority_trial, cli.notified_map_worker, cli.localization_cpu,
           cli.field_authority_probe, cli.snapshot_pause_s, cli.direct_safety, cli.fast_map_results, cli.field_fault_suite,
           cli.exercise_live_discovery, cli.separate_mission, cli.open_tape, cli.open_trial)
