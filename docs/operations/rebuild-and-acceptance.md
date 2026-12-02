# Rebuild and acceptance

Start with the exact field application for the result you want to repeat. Candidate 55 is the current Obstacle build. Candidate 53 is the fixed-build qualification package. The separate combined service profile adds active dual OTOS and has its own startup check. [Field builds and results](../../RELEASE.md) · [Combined service profile](../../src/competition/current/README.md)

| Stage | What to use | What to check before moving on |
| --- | --- | --- |
| Assemble the car | [Parts](../components.md) · [STEP and print files](../../models/) · [Assembly sequence](chassis-assembly.md) | The wheels turn freely, the steering clears the tower at both limits, and the differential passes the free-turn check. |
| Prepare the electronics | [Mainboard files and wiring](../../schemes/) · [Power and PWM](../hardware.md#power-distribution) | Check the supply rails with loads disconnected, then check centre steering and wheel direction with the car raised. |
| Build the Pi software | [Empty-SD-card procedure](../../config/pi5/#from-an-empty-sd-card) | Confirm LiDAR messages, the camera image, two distinct depth devices and the assigned floor-sensor buses. |
| Check sensor geometry | [Stationary sensor and odometry setup](calibration-and-test-suites.md) · [Obstacle depth and fisheye checks](#depth-and-fisheye-calibration) | The physical mounts and sensor identifiers agree with the calibration. The separate check captures pass. |
| Start the field package | [Package check and first drive](../testing/b53/#repeat-a-field-start) · [Desktop controller tests](../../REPRODUCE.md#check-the-competition-application-on-a-desktop) | At the motor-disconnected check, verify the ready state, physical button and sensed direction. For a field repeat, use the matching layout card and record the package and calibration. |

## Depth and fisheye calibration

This procedure regenerates the pair of floor priors and the candidate camera's radial and image-centre correction. Use the specified 18 mm depth-lens height above the mat and the CAD mount angles. The calculation uses the reference lens projection and fixed camera height from Candidate 55. Retain the same IMX219 board, lens, image crop and mount geometry so those settings carry over. Save the original field package for repeating its checks, and keep the new calibration with the rebuilt car's records.

### Check the fitter on recorded inputs

Download and extract [Candidate 55](../testing/b53/candidate-55.tgz) into a clean directory, set `C55` to its absolute path, and run from the journal root with Python 3.12 and NumPy. Set `CAL` to the input directory and choose two new output paths.

```bash
CAL=docs/testing/perception-calibration
python -B tools/experiments/obstacle_calibration.py --package "$C55" fit \
  --depth-fit "$CAL/depth-fit.npz" --depth-check "$CAL/depth-check.npz" \
  --rgb-fit "$CAL/rgb-fit.csv" --rgb-check "$CAL/rgb-check.csv" \
  --report calibration-check.json --output obstacle-calibration.json
```

The saved clear-mat captures contain 37 frames per sensor for fitting and 38 per sensor for checking. The separate check gives **2.09 mm left and 2.28 mm right** median absolute floor residuals. The 90th percentiles are 4.96 and 5.80 mm. The fisheye fit uses 15 manually marked sign-edge observations. Six marks from four other passages in the recording give **0.69 px radial RMS error**. The report hashes all four inputs and the emitted profile so you can trace the numbers and the calibration to the same run. [Recording fingerprints](../testing/perception-calibration/fixtures.json) · [Fit implementation](../../tools/experiments/obstacle_calibration.py)

### Capture and fit on a rebuilt car

1. Disconnect the drive motor and steering servo. Set up the [Pi environment and zero-duty PWM](../../config/pi5/#boot-configuration-and-pwm). Stop the application and any other camera or actuator owner. Identify the two depth devices by physical side using the [serial mapping](../../config/pi5/#depth-devices-for-the-recorded-obstacle-packages).
2. Set `DEPTH_LEFT` and `DEPTH_RIGHT` to those device paths. Place the car on a flat, empty part of the competition mat. The fit uses the clear floor directly in front of both units. Take two captures at separate placements on the mat, with the same mount and tyre setup. Check that the view has adequate horizontal and range coverage.

   ```bash
   python -B tools/experiments/obstacle_calibration.py --package "$C55" capture-depth \
     --left-device "$DEPTH_LEFT" --right-device "$DEPTH_RIGHT" \
     --actuators-disconnected --output depth-fit.npz
   ```

   Repeat with `--output depth-check.npz`. The capture command uses the recorded SEN0581 reader to confirm `UNIT=0`, discards the first four frames, and writes 36 raw frames per side. It requires the competition service to be inactive and compares zero motor duty before and after the capture.

3. Use a still from the Pi's 1100 × 1100 centre crop for each fisheye placement. Keep the image unmirrored. The [camera preview](calibration-and-test-suites.md#camera-and-lidar-alignment) and [sampling code](../../src/competition/current/tools/measurement/obstacle_bench/live_perception_shadow.py) show the operating camera view. Use a vertical ruler or measured sign on the mat. Measure the marked edge point's forward and left coordinates from the camera lens's projection onto the mat, and its height above the mat, all in metres. Mark that same point in the image. Use pixel column from the left and row from the top, both starting at zero. Spread the fit placements around the car and reserve separate placements for the check.
4. Save `rgb-fit.csv` and `rgb-check.csv` with the header below. Include at least six marks and two group IDs in each file. Give every placement its own group ID and use different IDs for fitting and checking. [Example input rows](../testing/perception-calibration/rgb-fit.csv)

   ```csv
   group,forward_m,left_m,height_m,column_px,row_px
   ```

5. Run the fit command above with your four files. The check limits are 4.5 mm median and 12 mm 90th percentile for each depth sensor, and 3 px radial RMS and 6 px maximum radial or tangential error for the camera marks. These are acceptance limits for this fitting procedure. If a check fails, use the residuals to find a reversed device, a misaligned mount, a contaminated floor capture or a bad image mark. Capture again after correcting the cause.

### Apply and check the new profile

Use the profile file only from a fit that prints `qualified: true`. For the combined service profile, set `CARLTRON_OBSTACLE_CALIBRATION` to the absolute path of the new JSON in the [robot environment](../../config/pi5/robot.env.example). Set the two device paths there as well. Use the foreground `combined --check` followed by its motor-disconnected run. The latter must see both sensors and use the fresh physical button to leave the readiness gate.

For Candidate 55, make a second extraction and replace `tools/measurement/profiles/competition-obstacle-camera.json` in that copy with the new file. The untouched extraction remains the reference for the published field evidence. Keep `calibration-check.json` with the rebuilt car. The detector records the applicable calibration SHA-256 for each drive. With the new profile selected and drive outputs disconnected, prepare a known Obstacle layout and check empty, 50, 100 and 150 mm positions with both colours. Confirm the detected height and effective colour before a powered repeat. [Candidate 55 stationary and field commands](../testing/b53/#repeat-a-field-start) · [Surprise Rule evidence and lane decisions](../testing/b53/#modified-sign-decisions)
