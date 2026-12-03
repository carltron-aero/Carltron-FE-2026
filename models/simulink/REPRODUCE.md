# Reproduce the recorded studies

Use the [Layout 08 reader kit](layout-08/Layout-08-reader-kit.zip) to check the controls and the physical sign at the west gate. The full MATLAB Project contains the [paired Simulink course](#rerun-the-headline-pair-in-simulink) and the [moving-car optical audit](#verify-the-moving-car-result), which checks the camera readings used by the real planner and where the car passed. Both downloads include saved inputs and run offline in MATLAB R2026b. [Full MATLAB Project](Carltron-Matrix-MATLAB-Project.zip) · [Project checksum and verification](project-release.json)

## Check the Layout 08 controls and physical sign

Extract the [Layout 08 reader kit](layout-08/Layout-08-reader-kit.zip) into a writable folder and make that folder current in MATLAB R2026b. Run these commands.

```matlab
addpath(fullfile(pwd, "code"))
verifyLayout08Crossings(pwd)
verifyWestGateResult(string(pwd))
```

`verifyLayout08Crossings` recounts the nine west-gate crossings from the three control drives. The virtual red sign and empty gate should show three inside crossings each, and the virtual green sign should show three outside crossings. `verifyWestGateResult` compares the first approach with its saved prediction. The sign qualified 1.24 s later than predicted, and the car crossed the gate 0.26 s earlier. All three checks, including the axle position at crossing, should fall within their preset tolerances. The script writes `matlab-field-verification.json` with `checks_passed` set to `true`.

To rebuild the first-approach model in Simulink from its two inputs, follow the README in the kit. [Layout 08 prediction and physical results](README.md#would-a-real-sign-produce-the-same-result)

## Rerun the headline pair in Simulink

Run the following from the top level of the extracted MATLAB project in R2026b with Simulink. Set `pyenv` to use in-process Python 3.12 with NumPy, OpenCV and Pillow. This runs the two policies on the same clockwise course and writes new trajectories and scores to the selected output directory.

```matlab
addpath("models/simulink/full-mission/field-test")
env = pyenv;
runSightlineComparison(string(env.Executable), string(tempname), "late_cw")
```

We ran this on a clean extraction of the downloadable project. Both simulated cars parked. The reference chose an unsupported colour and passed correctly **9 of 12** times in **62.34 s**. The revised policy passed correctly **12 of 12** times in **67.51 s**. The gap at the affected pillar rose from **86.84 to 101.36 mm**, while the smallest gap across all pillars fell from **75.91 to 43.52 mm**. The resulting `paired-scores.json` separates those two clearances. [Native run receipt](native-headline-receipt.json) · [Scenario and evidence](full-mission/field-test/SIGHTLINE.md)

## Recompute the saved outcomes

From the repository root, `python -B models/simulink/check_matrix_archive.py` verifies the download, checks the editable model fingerprint and recounts the six-pair case ledger. Then run the command below from the extracted MATLAB Project with Python 3.12 and NumPy. It reads the saved native trajectories and decision timestamps, checks them against the frozen inputs and chassis outline, and recomputes the scores. It also recomputes the five moving-car audits from the stored camera votes and optical positions.

```sh
python -B models/simulink/check_saved_trajectories.py
```

| Check | Expected outcome |
| --- | --- |
| Matched clockwise Simulink case | Original 9/12 passes and rejected. Revised 12/12 passes and accepted. |
| Six visibility cases in Simulink | Holds at 240 and 280 mm, pass and park at 320 mm, each at two delivery delays. |
| Five moving-car audits | Four accepted drives and one rejected drive. The rejected drive parked after passing the virtual pillar on the wrong side three times. |

[Saved clockwise trajectories](full-mission/field-test/results/sightline-headline/) · [Saved boundary trajectories and fixtures](full-mission/field-test/results/sightline-boundary/)

## Regenerate the result in MATLAB

For a fresh native run, open MATLAB in the extracted ZIP's top-level folder and run the following. Set `pyenv` to use in-process Python 3.12 with NumPy, OpenCV and Pillow. Use a new destination on each run.

```matlab
addpath("models/simulink")
environment = pyenv;
runAwardChecks(string(environment.Executable), string(tempname))
```

We ran this command from the clean download in MATLAB R2026b. It writes the six matched comparisons, six visibility cases and five saved moving-car audits to separate folders. The original policy meets one matched expectation and the combined policy meets all six. The visibility checks give four holds and two passes with parking. The moving-car audit verifies the twelve observations used for the corrected colour decision and its three passing sides. The regenerated run preserves all recorded crossing counts and decisions. Two simulated wall-clearance minima differ by at most 0.03 mm. [Native check results and input fingerprints](native-award-checks.json)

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

## Rerun the models against field motion

From the engineering repository root, run these two comparisons in MATLAB with Simulink. The first uses the same archived LiDAR fits and odometry for both clock choices and scores the resulting steering poses against the field cameras. The second compares the original and calibrated predictions of each reverse turn with its camera-measured endpoint.

~~~matlab
addpath("models/simulink")
runRecordedStudies("localization")
arc = fullfile(pwd,"models","simulink","parking-arc","mission-transfer");
addpath(arc)
result = runMissionTransfer(arc,tempname);
disp(result(result.shiftMs == 0 & result.startSource == "onboard" & ~result.usesObservedFinalYaw, :))
~~~

The localisation output reproduces 15 per-camera and clock-shift rows from four drives. The reverse-turn output reproduces nine summary rows, including the primary comparison of **17.66 mm against 7.46 mm median position error** across nine turns. [Native comparison record](native-field-transfer.json)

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
