# Check the results and repeat a drive

The desktop check recalculates results from the journal's saved measurements. The live-field procedure below takes a rebuilt car from the first sensor check to an Open or Obstacle run using the packaged launcher. [Release files](RELEASE.md)

## Check the published results on a desktop

Use Python 3.12 from the top-level folder. The first command verifies the downloaded files. The second checks the archived measurements, reruns the packaged planner on a recorded sign and recalculates the field results. Both use the files in the download and require only the Python standard library.

```sh
python -B tools/check_release.py
python -B tools/experiments/reproduce.py
```

| What you should see | How the command obtains it |
| --- | --- |
| **103 of 105** Obstacle validation runs finished. Median recorded driving time was **36.4 s**. | Counts runs with at least three laps and a confirmed park, takes the median of their recorded driving times, and identifies both one-lap timeouts. [Run table](docs/testing/data/june-obstacle-runs.csv) · [Recorded settings](docs/testing/data/june-validation-configurations.json) |
| **112 of 119** current-motor parallel-parking attempts finished inside the bay. | Recounts the contained finishes from 30 campaigns on the mat. [Parking campaign](docs/testing/parallel-parking.md#recorded-bay-test-outcomes) |
| **37.48 s** and **40.09 s** for two three-lap drives with a parallel park on the six-sign course. | Checks the elapsed times from the first authorised moving command to the confirmed parallel park against the saved run records. [Field runs and conditions](docs/testing/international-integration.md#physical-signs-and-bay-dividers) |
| The packaged planner chooses the same **inside lane** as the car did in a recorded red-sign pass. | Feeds the confirmed colour and mapped position from the drive into the current gate planner and compares its result with the logged lane. [Red-sign trace](docs/testing/obstacle-decision.md#checking-the-same-decision-in-the-release) |
| **16.97 s** and **18.31 s** for two Open drives around a physical 1.4 m island. | Subtracts the first drive time from each confirmed rest time and reads the three intervening lap gates. [Open field trials](docs/testing/international-integration.md#three-open-laps-around-the-14-m-island) |
| **18.30 s** for the filmed Open drive. | Checks three lap timestamps and the interval from the first drive command to the confirmed stop. [Measured Open run](docs/testing/field-recipes/fdd7e.json) |
| **44.65 s** from the first authorised drive command to parked in run `2225a`. | Subtracts the drive and park timestamps in the command log. It finds the oldest command at the motor output, **41.4 ms** against a **60 ms** limit. It also runs the parking rest check on a saved stop, then asks whether the same code holds the car when the input includes creep or missing sensor readings. [Run record and code](docs/testing/field-2225a/) |
| **79 source files** match the recorded inventory and its floor-sensor update. | Compares the files against their saved SHA-256 checksums. It then prints the requested and measured speeds recorded in the two west-bay drives. [Source inventory](src/competition/) · [Field results](src/competition/field-results.json) |

To check the count by hand, open the run table, filter `phase` to `validation` and count the rows with at least three `laps` and `parking_confirmed` equal to `1`. The rows describe the live-sign validation campaign with perpendicular parking. For a single drive, follow the [recorded red-sign trace](docs/testing/obstacle-decision.md) from the first LiDAR return to the steering decision.

For the film's short-sign example, `python video/check_obstacle.py` turns the five visible rows and recorded range into roughly 50 mm of apparent height. It also shows which side the packaged rule chooses for a known 50 mm red sign. [Film observations](video/#obstacle-film-and-sensor-evidence)

For the MATLAB field audit, extract the project ZIP and follow the moving-car check in its guide. The audit recomputes the passing side from Optical Motion Tracking and checks whether the camera votes cited by the planner arrived in time. For the corrected colour reader, expect 12 supporting green observations and three correct passes. [MATLAB project](models/simulink/Carltron-Matrix-MATLAB-Project.zip) · [Audit method and inputs](models/simulink/full-mission/field-test/PILLAR-MATRIX.md#moving-car-with-a-virtual-pillar)

## Repeat a drive on the car

We verified that the onboard application starts on a freshly installed Raspberry Pi 5. Use the steps below to prepare a Pi, check the live sensor feeds with the motor outputs disabled and then select the field procedure.

1. Use the [bill of materials](docs/components.md) to select the fitted parts and the [assembly sequence](docs/operations/chassis-assembly.md) to fit and check them. Use the [complete STEP and printable parts](models/) for geometry and the [mainboard manufacturing and connector files](schemes/) for fabrication and wiring.
2. Install Ubuntu 24.04 arm64 and the pinned sensor stack. Start the LiDAR and load the ROS and Python environment in the application terminal. [Empty-SD-card guide](config/pi5/#from-an-empty-sd-card) · [Application environment](docs/setup.md#python-environment)
3. With the drive motor and steering servo disconnected, run `python3 src/competition/commission.py preview`. Confirm the scan rate, fisheye image, floor-odometry response and start input. Check the sensor offsets. [Stationary checks and observed sensor outputs](docs/setup.md#checking-the-sensors-before-driving) · [Calibration guide](docs/operations/calibration-and-test-suites.md)
4. Verify steering centre and drive direction with the car raised. Then choose a field setup and start its launcher from a foreground terminal on the Pi. [Raised-wheel checks](docs/operations/chassis-assembly.md#first-powered-checks)

| Field setup | Place on the mat | Read the result |
| --- | --- | --- |
| Live Open or Obstacle | Use a legal layout with the corresponding physical barriers and signs. After the local radio check, run `python3 src/competition/commission.py field` with the same calibration values used in preview. The launcher detects the mode and direction and waits for the physical start input. | Check the detected mode, each lap, the Obstacle passing sides and the finish. [Live-field procedure](docs/setup.md#commissioning-on-a-live-field) |
| Repeat the unloaded west-bay reference | Clear all physical signs and place the rear axle in the documented start window. `run_west_bay.py` supplies the four recorded sign slots and passing sides. | Compare lap count and elapsed time through confirmed park with the three-lap reference at **46.24 s**. [Field placement and commands](docs/setup.md#repeating-the-unloaded-west-bay-trial) |

[Full experiment procedures and figure reproduction](docs/testing/REPRODUCING.md) · [Engineering journal](README.md#journal-contents)
