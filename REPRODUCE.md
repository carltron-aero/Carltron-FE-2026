# Check the results and repeat a drive

Start with the exact application for the drive you want to repeat. The release guide links Candidate 55's short-sign repeats and Candidate 53's qualification block to their packages and layout cards. The rebuild guide covers assembly, an empty SD card, sensor calibration and acceptance checks. The `commission.py` procedures below accompany the earlier field studies and reproduce their original settings. [Competition release and field evidence](RELEASE.md) · [Rebuild and acceptance](docs/operations/rebuild-and-acceptance.md)

## Check the published results on a desktop

Use Python 3.12 from the folder that contains `README.md`. Run `check_release.py` first. It prints the edition and manifest fingerprint when every listed file matches. The rest of the commands recount the Obstacle campaign, reproduce the optical crossings and session voltage estimates, and check the supporting field studies. All seven commands use the files in the download and require only the Python standard library.

```sh
python -B tools/check_release.py
python -B tools/experiments/check_b53_campaign.py
python -B tools/experiments/check_short_sign_transfer.py
python -B tools/experiments/check_candidate55_geometry.py
python -B tools/experiments/check_field_context.py
python -B tools/experiments/check_field_crossings_and_continuity.py
python -B tools/experiments/reproduce.py
```

| What you should see | How the command obtains it |
| --- | --- |
| **103 of 105** Obstacle validation runs finished. The median time to the three-lap stop command was **36.4 s**. | Counts runs with at least three laps and a confirmed park, takes the median time to the stop command, and identifies both one-lap timeouts. [Run table](docs/testing/data/june-obstacle-runs.csv) · [Physical startup tally](docs/testing/data/physical-start-campaign.json) · [Recorded settings](docs/testing/data/june-validation-configurations.json) |
| **32 three-lap finishes with parking on 11 International Final layouts**. | Counts runs with three recorded lap splits and a confirmed park. In the fixed-build block it checks the required passing side for all four combinations of modified height and colour. [Surprise Rule campaign](docs/testing/b53/#modified-sign-decisions) |
| **34.99 s and 38.67 s** to the Candidate 55 parked confirmations. | Matches the sign position to the physical layout card and checks the order of the detector choice, required lane lock and recorded park on both repeats. [Short-sign comparison](docs/testing/combined-field-release.md#resolving-one-short-sign-assigned-to-two-positions) |
| **42 of 42** reconstructed crossings on the required side on the Candidate 55 repeats. | Checks the direction and lateral side at each sign plane from the saved rear-axle estimates and the original sign colours. It also recomputes the smallest sampled footprint gaps to the nominal field geometry. [Pose records, geometry and video review](docs/testing/field-evidence/#candidate-55-video-review) |
| **288 of 288 reconstructed sign crossings** were on the required side in the 16 finished drives across the planned Obstacle layouts. | Interpolates the onboard axle pose at each sign plane, checks the side against the layout card, and ties the starts and retry to their recorded application fingerprints. [Campaign evidence](docs/testing/planned-obstacle/) |
| **16 Open drives reached the third-lap stop** in one discharge session. | Matches the start clocks and uptimes, checks the saved stop rows and recalculates the median LiDAR arrival rate for each drive. [Continuity records](docs/testing/field-evidence/#open-power-session-continuity) |
| **At least 34.28 ms of command authority remained at each logged powered check.** | Reads the remaining lease at 67,108 motion-control checks and recalculates timing from 34,031 separately logged motor updates. [Control timing and source records](docs/testing/b53/#decision-and-motor-timing) |
| **24 correct-side crossings on the optical course.** | Interpolates the axle position at each sign plane, then places the body outline at the observed positions and headings to measure the smallest sampled gap to a nominal sign footprint. [Optical clearance check](docs/testing/field-evidence/#physical-passing-sides) |
| **112 of 119** current-motor parallel-parking attempts finished inside the bay. | Recounts the contained finishes from 30 campaigns on the mat. [Parking campaign](docs/testing/parallel-parking.md#recorded-bay-test-outcomes) |
| **37.48 s** and **40.09 s** for two three-lap drives with a parallel park on the six-sign course. | Checks the elapsed times from the first authorised moving command to the confirmed parallel park against the saved run records. [Field runs and conditions](docs/testing/international-integration.md#physical-signs-and-bay-dividers) |
| The packaged planner chooses the same **inside lane** as the car did in a recorded red-sign pass. | Feeds the confirmed colour and mapped position from the drive into the current gate planner and compares its result with the logged lane. [Red-sign trace](docs/testing/obstacle-decision.md#checking-the-same-decision-in-the-release) |
| **16.97 s** and **18.31 s** for two Open drives around a physical 1.4 m island. | Subtracts the first drive time from each confirmed rest time and reads the three intervening lap gates. [Open field trials](docs/testing/international-integration.md#three-open-laps-around-the-14-m-island) |
| **18.30 s** for the filmed Open drive. | Checks three lap timestamps and the interval from the first drive command to the confirmed stop. [Measured Open run](docs/testing/field-recipes/fdd7e.json) |
| **44.65 s** from the first authorised drive command to parked in run `2225a`. | Subtracts the drive and park timestamps in the command log. It finds the oldest command at the motor output, **41.4 ms** against a **60 ms** limit. It also runs the parking rest check on a saved stop, then asks whether the same code holds the car when the input includes creep or missing sensor readings. [Run record and code](docs/testing/field-2225a/) |
| The archived source and both competition software updates match their inventories. | Verifies the saved SHA-256 checksums, then prints the requested and measured speeds from the two west-bay drives. [Source inventory](src/competition/) · [Field results](src/competition/field-results.json) |

To check the count by hand, open the run table, filter `phase` to `validation` and count the rows with at least three `laps` and `parking_confirmed` equal to `1`. The rows describe the live-sign validation campaign with perpendicular parking. For a single drive, follow the [recorded red-sign trace](docs/testing/obstacle-decision.md) from the first LiDAR return to the steering decision.

Run `python -B tools/experiments/check_field_qualification.py` to count the 64 completed Open placements, check the matched parking runs, and recount the combined Obstacle sessions by build and outcome. [Campaign conditions and measurements](docs/testing/combined-field-release.md)

Run `python -B tools/experiments/check_otos_pair.py` to recalculate the speed agreement measured between the two installed floor sensors. [Floor sensor test and results](docs/testing/combined-field-release.md#checking-the-second-floor-sensor-at-race-pace)

For the film's short-sign example, `python video/check_obstacle.py` turns the five visible rows and recorded range into roughly 50 mm of apparent height. It also shows which side the packaged rule chooses for a known 50 mm red sign. [Film observations](video/#obstacle-film-and-sensor-evidence)

For the MATLAB field audit, extract the project ZIP and follow the moving-car check in its guide. The audit recomputes the passing side from Optical Motion Tracking and checks whether the camera votes cited by the planner arrived in time. For the corrected colour reader, expect 12 supporting green observations and three correct passes. [MATLAB project](models/simulink/Carltron-Matrix-MATLAB-Project.zip) · [Audit method and inputs](models/simulink/full-mission/field-test/PILLAR-MATRIX.md#moving-car-with-a-virtual-pillar)

To check the same recorded passages without MATLAB, run the command below from the repository root. It interpolates each crossing from independent optical samples, checks which camera votes were available at the decision, and prints the six archived Simulink comparisons. Expect the original red run to score zero of three despite a recorded park, and the revised and later red runs to score three of three.

```sh
python -B models/simulink/full-mission/field-test/verify_moving_transfer.py
```

The [stopping-reserve trace check](models/simulink/full-mission/envelope/#reproduction) also runs without MATLAB, with NumPy installed. It recalculates clearance and checks the speed-limit formula on the saved Simulink trajectories. In the matched late-green case, expect **36.0 mm** at the colour decision and a hold in the reference, and **73.7 mm** and a completed park with the speed cap.

## Check the competition application on a desktop

With Python 3.12, NumPy and OpenCV installed, run this from the journal root.

```sh
python -B tools/experiments/check_b53_release_behaviour.py --candidate 55
```

The checker verifies the package and extracts a clean copy. It compares the launcher output with the recorded physical-button and automatic-selection profile, then runs nine scenarios from the package with simulated inputs. The scenarios cover start classification, modified signs, wall evidence, recovery after braking or a late observation, and command expiry. Candidate 55 also runs two decision checks with paired colour and depth observations. The resolver selects one seat only when sufficiently recent observations support it. The check also matches the Open base package fingerprint against the six-placement field record. Use `--candidate 53` to check the application from the fixed-build campaign. [Application and qualification](docs/testing/b53/) · [Open placement ledger](docs/testing/data/open-field-qualification.json)

To reproduce the camera and depth checks on saved physical inputs, extract Candidate 55 and follow the [calibration command](docs/operations/rebuild-and-acceptance.md#check-the-fitter-on-recorded-inputs). It regenerates the JSON calibration profile and reports the residuals on the separate check inputs.

## Repeat a drive on the car

Use the [recorded field procedure](docs/testing/b53/#repeat-a-field-start) for the corresponding package. It covers the Pi environment, motor-inhibited check and physical-button start. Keep the physical bay dividers in place for the Obstacle layouts.

### Earlier field studies

The procedures below reproduce the original settings of the supporting field studies.

1. Use the [bill of materials](docs/components.md) to select the fitted parts and the [assembly sequence](docs/operations/chassis-assembly.md) to fit and check them. Use the [complete STEP and printable parts](models/) for geometry and the [mainboard manufacturing and connector files](schemes/) for fabrication and wiring.
2. Install Ubuntu 24.04 arm64 and the pinned sensor stack. Start the LiDAR and load the ROS and Python environment in the application terminal. [Empty-SD-card guide](config/pi5/#from-an-empty-sd-card) · [Application environment](docs/setup.md#python-environment)
3. With the drive motor and steering servo disconnected, run `python3 src/competition/commission.py preview`. Confirm the scan rate, fisheye image, floor-odometry response and start input. Check the sensor offsets. [Stationary checks and observed sensor outputs](docs/setup.md#checking-the-sensors-before-driving) · [Calibration guide](docs/operations/calibration-and-test-suites.md)
4. Verify steering centre and drive direction with the car raised. Then choose a field setup and start its launcher from a foreground terminal on the Pi. [Raised-wheel checks](docs/operations/chassis-assembly.md#first-powered-checks)

| Field setup | Place on the mat | Read the result |
| --- | --- | --- |
| Earlier live commissioning | Use a legal layout with the corresponding physical barriers and signs. After the local radio check, run `python3 src/competition/commission.py field` with the same calibration values used in preview. The launcher detects the mode and direction and waits for the physical start input. | Check the detected mode, each lap, the Obstacle passing sides and the finish. [Live-field procedure](docs/setup.md#commissioning-on-a-live-field) |
| Live Surprise Rule | Fit physical traffic signs of the applicable heights and the parking dividers. Compile the detector kernel and use the same two depth devices and calibration for the settings check, preview and field launch. | Record the passing side of each modified sign and the parked footprint. Keep the launch's source and calibration fingerprints with the result. [Exact Surprise Rule commands](src/competition/sign-detector/#prepare-the-pi-and-check-the-profile) |
| Repeat the unloaded west-bay reference | Clear all physical signs and place the rear axle in the documented start window. `run_west_bay.py` supplies the four recorded sign slots and passing sides. | Compare lap count and elapsed time through confirmed park with the three-lap reference at **46.24 s**. [Field placement and commands](docs/setup.md#repeating-the-unloaded-west-bay-trial) |

[Full experiment procedures and figure reproduction](docs/testing/REPRODUCING.md) · [Engineering journal](README.md#journal-contents)
