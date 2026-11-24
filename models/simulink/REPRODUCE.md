# Reproduce the recorded studies

The two main checks answer different questions. The paired Simulink mission tests how the two policies drive the same course. The moving-car audit checks the colour readings that reached the real planner and where the car passed. Both run offline in MATLAB R2026b. The project includes the editable model, recorded inputs and verification shortcuts. [Download the MATLAB Project](Carltron-Matrix-MATLAB-Project.zip) · [Release checksum and verification](project-release.json)

## Run the paired Simulink mission

Open the extracted project in MATLAB with Simulink, or add `full-mission/field-test` to the MATLAB path from this directory. Use Python 3.12 with NumPy, OpenCV and Pillow. The first comparison runs the archived and revised planners on the same clockwise course. The second keeps the revised planner and course fixed while changing when the camera sees the pillar and how long delivery takes.

```matlab
environment = pyenv;
out = fullfile(tempdir,"carltron-matrix");
runSightlineComparison(environment.Executable,fullfile(out,"paired"),"late_cw")
runSightlineBoundary(environment.Executable,fullfile(out,"visibility-boundary"))
```

The archived planner should produce 9 of 12 correct passes and the revised planner 12 of 12. Both park. The output contains the case settings, trajectories, observations and geometric scores, including when the planner committed to a colour and how close the car came to the pillars. [Acceptance criteria and expected results](full-mission/field-test/SIGHTLINE.md)

## Verify the moving-car result

From the repository root or the extracted MATLAB Project, run the commands below in MATLAB. This audit uses the saved camera decisions and Optical Motion Tracking positions. It needs neither Simulink nor a connection to the car.

```matlab
addpath("models/simulink/matrix-project")
matrixAuditMovingTransfer(fullfile(tempdir,"carltron-moving-transfer"))
```

[Moving-car test method and recorded samples](full-mission/field-test/PILLAR-MATRIX.md#moving-car-with-a-virtual-pillar)

The output includes five archived drives. For `association-b-eed5f`, it should report 33 rejected red readings, 38 retained green readings, 12 timely green observations supporting the planner's first confirmation, and three correct-side crossings. The original red drive should fail the side check even though it parked.

## Reproduce the other recorded studies

For the vehicle fit, camera model and seeded course tests, start with the field and camera guide. The full-mission guide explains the Simulink feedback loop and links the five original cases and their browser replay. The stopping-reserve study gives the cases where the model holds and where it can still pass. [Field and camera experiments](full-mission/field-test/#reproduce-the-experiments) · [Multi-pillar Simulink model](full-mission/field-test/SENSOR-MISSION.md#reproduce) · [Full-mission guide](full-mission/) · [Browser replay](full-mission/index.html) · [Stopping-reserve study](full-mission/envelope/)

Open this directory in MATLAB and run one study at a time. Each call returns a separate writable output directory unless a destination is supplied as the second argument.

```matlab
localization = runRecordedStudies("localization");
timing = runRecordedStudies("mission-timing");
launch = runRecordedStudies("parking-launch");
signs = runRecordedStudies("sign-holds");
```

| Study | Editable model | Result to inspect |
| --- | --- | --- |
| [LiDAR timestamps at steering](localization-timing/) | [Recorded pose propagation](localization-timing/results/carltron_recorded_localization.slx) | [Independent optical comparison](localization-timing/results/localization-summary.csv) and [coverage](localization-timing/results/coverage.csv) |
| [LiDAR support and safety snapshot age](mission-timing/) | [Recorded mission timing](mission-timing/results/carltron_mission_timing.slx) | [Timing summary](mission-timing/results/timing-summary.csv) and [individual ticks](mission-timing/results/timing-predictions.csv) |
| [Parking launch](parking-launch/) | [Duty ramp acquisition](parking-launch/launch-simulink/results/parking_launch_acquisition.slx) | [Paired starts](parking-launch/launch/launch-results.json) and [completed PWM writes](parking-launch/launch-deployment/matlab-result.json) |
| [Sign voting](sign-holds/) | [First-window monitor](sign-holds/reproduced/carltron_first_window_monitor.slx) | [Per-hold comparison](sign-holds/reproduced/decision-comparison.csv) and [monitor checks](sign-holds/reproduced/monitor-verification.json) |
| [Braking](braking/) | [Full-brake response](braking/brake-response/results/parking_full_brake_response.slx) | The study page distinguishes the odometry fit from the camera timing check. |
| [Lane speed control](parking-control/) | [Production lane comparison](parking-control/runtime-comparison/parking_production_lane_comparison.slx) | Follow the study commands to run the archived controller with Python 3.12. |
| [Reverse-arc geometry](parking-arc/) | [Driven mission transfer](parking-arc/mission-transfer/reverse_arc_endpoint_geometry.slx) | Follow the study commands to compare endpoint forecasts against the recorded optical checks. |

The support-age model stores the input rows in its model workspace. A Simulink step indexes one row while the original elapsed times remain in the fixture. To reproduce the clock and delay variants after a change, edit the MATLAB Function block in the saved model or edit [the corresponding source](mission-timing/evaluateSupportAge.m) and run the study again. The two versions serve different purposes because the runner rebuilds the model. Independently compare a fresh model result with the recorded rows using Python 3 from this directory.

```text
python mission-timing/check_timing_results.py MATLAB_OUTPUT_DIRECTORY
```

[Return to the modeling chapter](README.md)
