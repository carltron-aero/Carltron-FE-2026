# Carltron Mission Lab

[Closed-loop field simulation](field-test/SENSOR-MISSION.md) adds ray-cast LiDAR, wall-aided odometry and the archived onboard colour reader to full-course tests. The earlier focused obstacle fixtures below isolate stopping distance and authorization expiry.

The [field and camera study](field-test/) connects the vehicle model to recorded motion and exercises the archived controller with colour read from rendered pixels. Its replay shows the same camera exposure with both pillar colours and the resulting change in trajectory in the closed-loop simulation.

In a late sign discovery, the car can complete three laps and park even after passing the sign on the wrong side. We need to score the decision where it mattered, while the car could still stop, make room and take the correct lane. Mission Lab runs the archived competition controller in a feedback loop so a change to motion changes the next observation, the next route and the final park.

## Run a mission

Open the lab folder in MATLAB R2026b. This uses Simulink and an in-process Python 3.12 installation with NumPy.

```matlab
configuration = pyenv;
destination = fullfile(tempdir, "carltron-mission-results");
report = runMissionLab(configuration.Executable, destination);
```

If MATLAB has not selected the intended Python interpreter, pass the full executable path as the first argument. To run only the nominal counterclockwise mission, use `runMissionLab(pythonExecutable, destination, "smoke")`. The archived controller and adapters only work with simulated inputs here. No robot, Pi, network service or camera is needed.

The [native Simulink model](results/carltron_mission_lab.slx) advances in 10 ms steps. The model's rear-axle plant takes requested speed and normalized steering and returns the next pose and velocity. The archived planner, sign memory, command authority and motion owner decide what the plant can apply. This is the same closed loop for departure, the three laps, and the parking sequence. The model's MATLAB Function block contains the [vehicle equations](carltronMissionPlant.m). The [controller bridge](mission_bridge.py) keeps the original software modules in `runtime` and instruments only the test harness around them. The [replay](index.html) draws the trajectories written by Simulink.

Inside the model, the Unit Delay separates consecutive controller ticks. The controller and simulated sensors see the previous tick's vehicle output. Cutting authorization frames changes the simulated trajectory, so the controller must steer, settle and park using the resulting later states. The original authorization policy is still evaluated by the archived motion owner. The adapter tolerates stale steering labels on stopped commands so the independent scorer can check the brake and authority fields themselves.

## Score the parts a finish flag misses

For both directions the synthetic sign becomes visible late, once it is within 0.32 m and in the viewing sector. The harness derives the synthetic detections from the changing vehicle pose, gives them to the real obstacle tracker, and uses a simulated camera classification. Turning or retreating therefore changes when the controller sees the sign. The startup uses modeled LiDAR returns. The moving controller receives the simulated pose rather than a reconstructed output of the full production estimator.

The test variations compare a mirrored sign, a 160 ms silence in issuing new authorizations, a reduced modeled braking rate, and the two faults combined. The silence interrupts the new authorization frames while leaving steering and braking checks active. The 20% change in deceleration is a sensitivity question. We do not treat it as a calibrated drop in braking from any particular physical run.

The [independent scorer](check_missions.py) reads the resulting state trajectory outside MATLAB and the robot code. It interpolates the rear axle's crossing for each of the three passes, compares the side with the required colour, and rotates the measured body outline to check separation from the sign and walls. It inspects all motion requests during watchdog expiry. The nominal crossing results also have a parity check against the original Python vehicle in the archived harness.

```text
python check_python_fixture.py
python check_missions.py MATLAB_OUTPUT_DIRECTORY
python make_replay.py MATLAB_OUTPUT_DIRECTORY
```

The recorded field work measured real estimator timing and real parking and used external Optical Motion Tracking for comparison. The mission simulation tests how the controller reacts when motion feeds back into the next decision. The preloaded physical course in the journal used known sign sides. That evidence cannot establish physical clearance for a late-discovery manoeuvre. This model also leaves tyre slip, electrical behavior and Linux scheduling outside the vehicle loop.

## Results

In an earlier closed-loop test with the Python vehicle, the first pass at the late green sign was **48.3 mm on the wrong side** at the rear axle. The modeled body touched the sign and the controller still reported parked. That is why each case below is scored on the way to the bay, including all three crossings. [Earlier signed crossing witness](results/earlier-green-witness.json)

| Simulated case | Correct passes | Minimum sign clearance | Parked at rest |
| --- | ---: | ---: | --- |
| Late green | 3/3 | 19.3 mm | Yes |
| Mirrored late red | 3/3 | 19.4 mm | Yes |
| 160 ms without authorization | 3/3 | 18.9 mm | Yes |
| 20% lower braking rate | 3/3 | 18.7 mm | Yes |
| Gap with lower braking rate | 3/3 | 18.6 mm | Yes |

In the gap-only case, the motion owner requested braking **50 ms** after the first omitted authorization. A nonzero authorized request returned **160 ms** after that first omission. The simulation evaluates commands at 10 ms intervals. Real authorizer and braking latency are measured separately. [Independent scores](results/independent-score.json) · [Controller checks](results/mission-results.json)

![Full-mission path and response to omitted authorizations](mission-comparison.png)

[Optical localization study](../localization-timing/) · [Loaded field timing](../mission-timing/) · [Measured parking launch](../parking-launch/)

## Stressing the recovery

The [late-sign stopping-reserve experiment](envelope/) adds independent coarse range, delayed colour delivery and missed observations. It compares the baseline and a native speed-cap candidate under matched conditions, then reruns boundary cases in Simulink. The case library supplies the parameters and each native trajectory retains both the controller request and the speed applied to the model.

## Source

The frozen controller comes from `competition-live-offset.tgz` with SHA-256 `5b756f57a9087e6b05c9f76ff746f6e65d81a209d4cc14fd06c49726353eae5a`. The unmodified test-harness file has SHA-256 `4ec602babf1ef930c5cb7277703fa125069ff307a7fe6e603a378243e0fde66c`. The original plant branch remains in the bridge for numerical comparison. The simulator adds no route, obstacle colour, or parking state to the production planner outside the existing observation channels.
