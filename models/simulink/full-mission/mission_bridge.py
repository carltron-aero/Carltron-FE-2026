"""Connect the frozen competition test harness to a Simulink vehicle.

Only the archived test harness receives hooks. The production modules
maintain their normal planner, authorization and motion-owner behavior.
"""
from array import array
from contextlib import ExitStack, nullcontext
import hashlib
import json
import math
from pathlib import Path
from queue import Queue
import sys
from threading import Thread
from unittest.mock import patch


HARNESS = "runtime/src/tests/competition_parking_simulation.py"
PHASE = {"idle": 0, "lap_stop": 2, "parking_entry": 3, "parking_final": 5, "parked": 6}


def load_harness(root):
    file = root / HARNESS
    source = file.read_text(encoding="utf-8")
    start = source.index("    def exercise(")
    end = source.index("    def test_both_directions_and_all_lanes", start)
    body = source[start:end]
    signature = "witness=None, approach_offset=None):"
    authorization = "grant = evaluator.frame()"
    plant_end = "                    if discovered_sign and abs(position.x-real_slot"
    assert body.count(signature) == body.count(authorization) == body.count(plant_end) == 1
    body = body.replace(signature, "witness=None, approach_offset=None, bridge=None):")
    body = body.replace(authorization,
        "grant = evaluator.frame() if bridge is None or not bridge.authority_silent(clock-100.) else None")
    # The nominal harness asserts every logged fast-steering sample still has
    # authority. During the injected gap, a stopped command can carry the
    # previous steering diagnostics. Only the independent scorer counts expiry.
    steering_guard = 'if command.get("steering_tracking") == "fast":'
    assert body.count(steering_guard) == 1
    body = body.replace(steering_guard, 'if command.get("steering_tracking") == "fast" and ('
        'bridge is None or command.get("reason") != "mission_command_expired"):')
    sensor_range = 'visible_range = .32 if late_discovery and not sign_samples else .75'
    delivery = 'color_measurements=sign_samples[-16:],'
    assert body.count(sensor_range) == body.count(delivery) == 1
    body = body.replace(sensor_range, sensor_range + """
                            if bridge is not None and late_discovery and not sign_samples:
                                visible_range = bridge.first_sight_range()
""".rstrip())
    body = body.replace(delivery, '''color_measurements=(sign_samples[-16:] if bridge is None
                                                                  else bridge.deliver_colour(sign_samples, clock)),''')
    vote_end='age_ms=5., confidence=.96))'
    assert body.count(vote_end)==1
    body=body.replace(vote_end,vote_end+'''
                                    if bridge is not None and bridge.pixel_camera is not None:
                                        label, confidence = bridge.pixel_camera.observe(clock-100., position, real_slot, sign_color)
                                        sign_samples[-1].update(label=label, confidence=confidence)
'''.rstrip())
    perception = 'owner.shared.update_runtime_perception(pose, fit, sensed, empty, empty, empty, clock)'
    assert body.count(perception) == 1
    body = body.replace(perception, '''if bridge is not None:
                            bridge.observe_sign(clock-100., position, sensed, real_slot)
                        ''' + perception)
    single = "                        if discovered_sign:\n                            dx, dy = real_slot"
    assert body.count(single)==1
    body=body.replace(single, """                        if bridge is not None and bridge.course is not None:
                            sensed=bridge.course.sense(bridge,owner,args,pose,position,clock,index,obstacle_slots,detect_obstacle_slots)
                        elif discovered_sign:
                            dx, dy = real_slot""")
    pose_write="                    owner.shared.otos = pose"
    assert body.count(pose_write)==1
    body=body.replace(pose_write,"""                    if bridge is not None and bridge.sensor_course is not None:
                        x_est,y_est,yaw_est=bridge.sensor_course.motion(clock-100.,position,args,obstacle_slots)
                        pose.x,pose.y,pose.h=x_est,y_est,math.degrees(wrap(yaw_est))
                        pose.vx,pose.vy=speed*math.cos(yaw_est),speed*math.sin(yaw_est)
"""+pose_write)
    fit_write="                        sensed = list(args.resume_obstacles) if owner.shared.race_world_restored else []"
    body=body.replace(fit_write,"""                        if bridge is not None and bridge.sensor_course is not None:
                            fit=bridge.sensor_course.estimate(pose,LidarPoseEstimate)
"""+fit_write)
    park_check="                        self.assertGreaterEqual(min(bay.margins(position)), 0.0)"
    assert body.count(park_check)==1
    body=body.replace(park_check,park_check+"""
                        if bridge is not None:
                            bridge.terminal_park = True
""".rstrip())
    before = body.index("                    speed += max(-3.0*dt")
    after = body.index(plant_end, before)
    default_plant = body[before:after]
    body = (body[:before] + "                    before_plant = position\n                    if bridge is None:\n" +
            "".join("    " + line for line in default_plant.splitlines(keepends=True)) +
            """                    else:
                        steer = command["steering_norm"]
                        x, y, yaw, speed, yaw_rate = bridge.exchange(
                            clock-100., position, speed, yaw_rate, target, command, rolling,
                            owner.shared.smart_parking["state"], owner.shared.unpark["state"],
                            maneuver, recorded_laps, real_slot, owner.shared.known_obstacle_colors.get(sign_id))
                        position = Position(x, y, yaw)
""" + body[after:])
    crossing="                        if pose.y <= sy < position.y:\n                            u = (sy-pose.y)/(position.y-pose.y)\n                            passing_offsets.append(pose.x + u*(position.x-pose.x) - sx)"
    assert body.count(crossing)==1
    body=body.replace(crossing,
        "                        if before_plant.y <= sy < position.y:\n"
        "                            u = (sy-before_plant.y)/(position.y-before_plant.y)\n"
        "                            passing_offsets.append(before_plant.x + u*(position.x-before_plant.x) - sx)")
    body=body.replace("int(pose.y <= sy)","int(before_plant.y <= sy)")
    # The archived witness crosses one northbound straight. On a rule draw,
    # the independent scorer checks all four straights in field coordinates.
    witness_start = "                    self.assertEqual(owner.shared.known_obstacle_colors.get(sign_id), sign_color)"
    witness_end = "                elif virtual_layout is None:"
    assert body.count(witness_start) == body.count(witness_end) == 1
    first_check = body.index(witness_start)
    after_checks = body.index(witness_end, first_check)
    body = (body[:first_check] + "                    if bridge is None or not bridge.config.get('layoutDraw'):\n" +
            "".join("    " + line for line in body[first_check:after_checks].splitlines(keepends=True)) +
            body[after_checks:])
    namespace = dict(__file__=str(file), __name__="carltron_frozen_mission_harness")
    directory = str(file.parent)
    if directory not in sys.path:
        sys.path.insert(0, directory)
    exec(compile(source[:start] + body + source[end:], str(file), "exec"), namespace)
    return namespace["ParkingSimulation"], hashlib.sha256(file.read_bytes()).hexdigest()


class Mission:
    def __init__(self, folder, scenario):
        self.root = Path(folder)
        self.config = json.loads(scenario)
        self.harness, self.harness_sha = load_harness(self.root)
        self.responses = Queue()
        self.commands = Queue()
        self.worker = Thread(target=self.run, daemon=True)
        self.finished = False
        self.outcome = {}
        self.last = None
        self.started = False
        self.sign_range = -1.
        self.first_detection = None
        self.first_classification = None
        self.first_commit = None
        self.first_raw_return = None
        self.raw_attempts = 0
        self.navigation_response = False
        self.pixel_camera = None
        self.course = None
        self.sensor_course = None
        self.terminal_park = False
        self.empty_fallbacks = 0
        self.sightline_checks = []
        self.sightline_rearms = {}
        if self.config.get("pixelCamera"):
            camera_dir = str(self.root/"field-test"/"camera")
            if camera_dir not in sys.path:
                sys.path.insert(0,camera_dir)
            from mission_camera import MissionCamera
            self.pixel_camera = MissionCamera(self.config["blankUntilS"],self.config.get("observer","height"))
            if self.config.get("sensorCourse"):
                from sensor_course import SensorCourse
                import numpy as np
                outline=json.loads((self.root/"runtime/src/prod/robot_core/parking_body.json").read_bytes())
                self.sensor_course=SensorCourse(self.config,self.pixel_camera.calibration,np.asarray(outline))
                self.course=self.sensor_course
            elif self.config.get("pillars"):
                from course_observations import CourseObservations
                self.course=CourseObservations(self.config,self.pixel_camera.calibration)

    def first_sight_range(self):
        return self.config.get("visibilityM", .32)

    def deliver_colour(self, samples, clock):
        lag = self.config.get("cameraLagS", 0.)
        # A completion cannot enter the planner before it is delivered. The
        # original request and result times still identify the observation.
        delivered = [item for item in samples if item["result_t"]+lag <= clock]
        if delivered and self.first_classification is None:
            self.first_classification = clock-100.
        return delivered[-16:]

    def observe_sign(self, time, position, tracks, slot):
        current = next((item for item in tracks if item.get("current")), None)
        self.sign_range = -1.
        if current is not None and self.first_detection is None:
            self.first_detection = time
        # A separate synthetic range channel returns forward distance, not a
        # sign ID, colour, passing side or classification. Detection follows
        # range and view limits, even when the primary tracker has no feature.
        if self.course is not None and self.course.pillars:
            if self.sensor_course is not None:
                if self.config.get("sightlineSurfaceGuard"):
                    ranges = [point for sid, points in self.course.cluster_returns.items()
                              if sid not in self.course.confirmed for point in points]
                else:
                    ranges=[r.get("centroid") for r in self.course.latest.values()
                            if r["id"] not in self.course.confirmed]
                x,y,heading=self.course.range.state
                c,s=math.cos(heading),math.sin(heading)
                forward=[(p[0]-x)*c+(p[1]-y)*s for p in ranges if p is not None
                         and abs(-(p[0]-x)*s+(p[1]-y)*c)<.22 and math.hypot(p[0]-x,p[1]-y)<.43]
                current=[distance for distance in forward if distance>0]
                depth=self.course.depth_range
                if depth is not None and self.config.get("useDepthReserve") and self.config["slot"] not in self.course.confirmed:
                    if depth<min(current,default=math.inf):
                        self.course.depth_reserved+=1
                        current.append(depth)
                if current:
                    self.sign_range=min(current)
                    if self.first_raw_return is None: self.first_raw_return=time
                return
            c,s=math.cos(position.yaw),math.sin(position.yaw)
            ahead=[(p["x"]-position.x)*c+(p["y"]-position.y)*s for p in self.course.pillars
                if p["id"] not in self.course.confirmed and abs(-(p["x"]-position.x)*s+(p["y"]-position.y)*c)<.22
                and (p["x"]-position.x)*c+(p["y"]-position.y)*s>0
                and math.hypot(p["x"]-position.x,p["y"]-position.y)<=self.config.get("rawRangeM",.43)]
            if ahead:
                self.sign_range=min(ahead)
                if self.first_raw_return is None:
                    self.first_raw_return=time
            return
        dx, dy = slot["x"]-position.x, slot["y"]-position.y
        forward = dx*math.cos(position.yaw)+dy*math.sin(position.yaw)
        lateral = -dx*math.sin(position.yaw)+dy*math.cos(position.yaw)
        if forward>0 and abs(lateral)<.22 and math.hypot(dx,dy)<=self.config.get("rawRangeM",.43):
            self.raw_attempts += 1
            if self.raw_attempts<=self.config.get("missFirstRawFrames",0):
                return
            self.sign_range = forward
            if self.first_raw_return is None:
                self.first_raw_return = time

    def authority_silent(self, t):
        first, last = self.config["silence"]
        return first <= t < last

    def exchange(self, t, position, speed, yaw_rate, target, command, rolling, park, depart,
                 maneuver, laps, slot, known):
        self.navigation_response = command.get("source") == "navigation" and target > 0
        if known and self.first_commit is None:
            self.first_commit = t
        phase = PHASE.get(park, 2 if maneuver is not None else 1)
        if depart != "done" and park == "idle" and command.get("source") not in ("navigation", "close_color_recovery"):
            phase = 0
        if maneuver is not None and park != "parked":
            phase = {"entry": 3, "staging": 4, "final": 5}.get(maneuver.leg, phase)
        self.last = [position.x, position.y, position.yaw, speed, yaw_rate, target,
                     command["steering_norm"], float(rolling), 0., t, float(max(laps, default=0)),
                     float(self.authority_silent(t)), float(command["actuation_allowed"]),
                     float(command.get("brake", False)), float(phase),
                     float(command["reason"] == "mission_command_expired"),
                     float(command.get("source") == "close_color_recovery"),
                     float(bool(known) and (self.course is None or self.sign_range < 0)),
                     float(slot["x"]), float(slot["y"]), self.sign_range]
        self.commands.put(self.last)
        state = self.responses.get(timeout=45)
        if state is None:
            raise RuntimeError("Simulink stopped before the mission ended.")
        self.returned = state
        return state

    def next(self, state):
        if not self.started:
            self.started = True
            self.worker.start()
        elif not self.finished:
            self.responses.put(list(state))
        if not self.finished:
            command = self.commands.get(timeout=45)
            if command is None:
                self.finished = True
                if self.last is None:
                    raise RuntimeError(self.outcome["error"])
                self.last = [*self.returned, 0., 0., 0., 1., self.last[9]+.01, self.last[10],
                             0., 0., 1., 6. if self.outcome["parked"] else self.last[14],
                             0., 0., self.last[17], *self.last[18:20], -1.]
            else:
                return array("d", command)
        return array("d", self.last)

    def run(self):
        witnesses = []
        settings = self.config
        comparison=nullcontext()
        if settings.get("requireColourEvidence"):
            from robot_core import navigation_global
            decide=navigation_global._color_confirmation_decision
            def evidence_only(samples,args,timed_out):
                answer=decide(samples,args,timed_out)
                if answer and answer.get("source")=="timeout_fallback_green" and not any(
                        answer["counts"].get(k,0) for k in ("RED","GREEN")):
                    self.empty_fallbacks+=1
                    return {}
                return answer
            comparison=patch.object(navigation_global,"_color_confirmation_decision",evidence_only)
        try:
            with ExitStack() as stack:
                stack.enter_context(comparison)
                if settings.get("sightlineApproach", settings.get("sightlineCandidate", False)):
                    from robot_core import navigation_global
                    from sightline_candidate import sightline_candidate
                    if self.sensor_course is None:
                        raise ValueError("The sightline candidate requires the sensor course.")
                    stack.enter_context(sightline_candidate(navigation_global, self))
                self.harness().exercise(settings["direction"], "center", bay_start=True, fast_steering=True,
                    lap_speed=settings["speed"], discovered_sign=(settings["slot"], settings["color"]),
                    late_discovery=self.course is None, witness=witnesses, bridge=self)
            self.outcome = dict(verified=True, parked=True, witness=witnesses[-1], error=None)
        except Exception as error:
            witness = witnesses[-1] if witnesses and "parked" in witnesses[-1] else {}
            self.outcome = dict(verified=False, parked=bool(witness.get("parked")),
                                witness=witness, error=f"{type(error).__name__}: {error}")
        self.outcome.update(config=settings, harness_sha256=self.harness_sha)
        self.outcome.update(firstDetectionS=self.first_detection,
                            firstClassificationS=self.first_classification, firstCommitS=self.first_commit,
                            firstRawReturnS=self.first_raw_return)
        if self.pixel_camera is not None:
            self.outcome.update(cameraEvents=self.pixel_camera.events,cameraExamples=self.pixel_camera.examples)
        if self.course is not None:
            self.outcome.update(courseEvents=self.course.events,coursePillars=self.course.pillars,
                                terminalParkChecked=self.terminal_park)
        if self.sensor_course is not None:
            course=self.sensor_course
            scanner=course.range
            self.outcome["parked"]=self.terminal_park
            self.outcome.update(sensorTrace=scanner.diagnostics,rangeDisplay=scanner.events,
                                scanCounts=[scanner.capture_count,scanner.use_count,scanner.accept_count],
                                colourQueries=course.probes, colourCommitments=course.commits,
                                simulatedContact=course.contact)
            if scanner.variant is not None:
                self.outcome["targetPillarReturns"] = scanner.pillar_returns
                self.outcome["approachReveal"] = dict(lidar=scanner.lidar_reveal.event,
                                                      camera=course.camera_reveal.event)
            if scanner.lidar_disturbance is not None:
                self.outcome["disturbedScans"] = scanner.disturbed_scans
            if settings.get("measureScanTiming"):
                self.outcome["scanTimingSummary"] = scanner.timing_summary()
            if course.depth:
                self.outcome.update(depthObservations=course.depth.events, depthImages=course.depth.images,
                                    depthRangeUses=course.depth_reserved)
        self.outcome["terminalParkChecked"]=self.terminal_park
        self.outcome["emptyFallbacksRejected"]=self.empty_fallbacks
        if settings.get("sightlineCandidate"):
            self.outcome["sightlineApproachChecks"] = self.sightline_checks
            self.outcome["colourRegistrationChecks"] = self.sensor_course.colour_registration
            self.outcome["sightlineRearms"] = self.sightline_rearms
        self.commands.put(None)

    def summary(self):
        return json.dumps(self.outcome)

    def sensor_outputs(self):
        if self.sensor_course is None:
            return array("d", [0.]*9)
        course=self.sensor_course
        scanner=course.range
        estimate=scanner.state.tolist()
        scan_age=1000.*(self.last[9]-scanner.scan[1]) if scanner.scan is not None else -1.
        query=course.probes[-1] if course.probes else None
        vote={"OTHER":0,"RED":1,"GREEN":2}[query[2]] if query else -1
        return array("d", estimate+[scan_age,scanner.sequence,vote,query[3] if query else 0.,
                                    self.empty_fallbacks,scanner.accept_count])

    def close(self):
        if self.started and self.worker.is_alive():
            self.responses.put(None)
            self.worker.join(timeout=10.)


def inspect(folder, scenario):
    """Run the unmodified vehicle branch to establish a parity target."""
    harness, digest = load_harness(Path(folder))
    config = json.loads(scenario)
    witnesses = []
    harness().exercise(config["direction"], "center", bay_start=True, fast_steering=True,
        lap_speed=config["speed"], discovered_sign=(config["slot"], config["color"]),
        late_discovery=True, witness=witnesses)
    return json.dumps(dict(witness=witnesses[-1], harness_sha256=digest))
