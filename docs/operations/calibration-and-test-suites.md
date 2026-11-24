# Calibration and test suites

Stop the main service before using these suites so that only one process owns the sensors and actuators. The OTOS suite is for manual measurements. The DriveBase suites command motion independently of the main runner.

```bash
sudo systemctl stop midcmbfol.service
```

Restart normal operation afterward:

```bash
sudo systemctl start midcmbfol.service
```

## Floor odometry for the validation build

The validation build corrects the sensor pose to the rear-axle midpoint. Its sensor offset is 126.1 mm forward and 16.1 mm right, with a mounting angle of 181° in the software convention. The runtime flags use metres for the translations and degrees for the heading. Use the following values for checks that need to reproduce the validation setup.

```text
--linear-scalar 1.028 \
--angular-scalar 0.99582 \
--otos-offset-x 0.1261 \
--otos-offset-y -0.0161 \
--otos-offset-h 181
```

The OTOS-only suite takes the same values with shorter offset flag names.

```text
--linear-scalar 1.028 \
--angular-scalar 0.99582 \
--offset-x 0.1261 \
--offset-y -0.0161 \
--offset-h 181
```

The encoder-off field build uses the [v50 OTOS profile](../../src/competition/tools/measurement/profiles/otos-spare-h20-r180-straight-cal-v50.json) and the [replacement motor's Drive/Brake calibration](../testing/drivetrain.md#competition-speed-feedforward). The [relocated primary OTOS](../hardware.md#measuring-motion) has a stationary check and needs a new optical-point and heading check before its geometry can be used for driving.

## Camera and LiDAR alignment

Check the alignment after disturbing the lens holder, scanner or camera mount. With both actuators disconnected and the LiDAR driver active, run `python3 src/competition/commission.py preview --camera-alignment` in the [prepared Pi environment](../setup.md#checking-the-sensors-before-driving). Place the car by hand where a traffic sign in a legal slot is visible to both sensors. Wait for the initial position to lock and for the map to report the sign. Repeat with red and green signs at several unobstructed bearings and distances within 1.70 m. The rear 60° sector is excluded in the validation setup.

Use **Cam Exact** to inspect a query. A zero display delta indicates that the preview found the frame used for classification. With display mirroring disabled, use the tinted pixels to inspect the sampled sector. The legacy preview draws the direction line with the opposite horizontal convention, so use the tint when checking alignment. The measured bearings and pixel counts are also written to the per-query camera CSV. Use a stationary car and a stationary pillar for this check. If the sector consistently misses the pillar, check the geometry. If the sector crosses the pillar and few pixels pass the brightness and saturation filters, inspect illumination and camera gain before changing the geometry. [Preview drawing](../../src/previous-version/src/prod/robot_core/cammanager.py#L752)

In the recorded colour-query setup the image ring has a radius of 502 pixels and is four pixels thick. On a 1100 × 1100 centre crop its centre is at column 562, row 544, with both indices starting at zero. Ring angle starts at the bottom of the image and increases toward the left. The normal query mapping is `(LiDAR bearing + 178.4°) modulo 360°`. If several bearings show a consistent angular bias, set `--camera-bearing-offset-deg` on the preview and repeat the stationary checks. Carry the confirmed value into the field command with the same option. If the ring misses the sign vertically in some directions, check the lens and mount against the [ring constants](../../src/previous-version/src/prod/robot_core/cammanager.py#L66). The [classifier](../../src/previous-version/src/prod/robot_core/cammanager.py#L280) tests the pixels after selecting that geometry.

## OTOS calibration

This suite reads and configures the sensor. Move or rotate the robot by hand for the calibration measurements.

Live readout:

```bash
python3 src/previous-version/src/tests/otos_calibration_suite.py live \
  --linear-scalar 1.028 \
  --angular-scalar 0.99582 \
  --offset-x 0.1261 \
  --offset-y -0.0161 \
  --offset-h 181
```

Measure angular scale before linear scale. For a new angular calibration, apply an angular scalar of 1.0 and turn through a known signed angle. Start and finish at rest, and save the samples so the measured change can be checked independently of the last wrapped heading.

```bash
python3 src/previous-version/src/tests/otos_calibration_suite.py angular \
  --actual-deg 360 \
  --linear-scalar 1.028 \
  --angular-scalar 1.0 \
  --offset-x 0.1261 \
  --offset-y -0.0161 \
  --offset-h 181 \
  --csv /tmp/otos_angular.csv \
  --out /tmp/otos_angular.json
```

The tool unwraps the sampled headings and divides the reference rotation by the measured rotation. With a unit input scalar, that ratio is the candidate replacement. With an existing scalar applied, the ratio is a correction factor to multiply by that scalar. For example, a measured 358° on a 360° turn gives a factor of about 1.0056.

For linear calibration, leave the linear scalar at 1.0 and use the calibrated angular scalar. Measure a straight displacement of the rear axle on the competition surface. The example retains the validation-build angular value. Replace it if a new angular calibration supplies a different value.

```bash
python3 src/previous-version/src/tests/otos_calibration_suite.py linear \
  --actual-m 1.0 \
  --linear-scalar 1.0 \
  --angular-scalar 0.99582 \
  --offset-x 0.1261 \
  --offset-y -0.0161 \
  --offset-h 181 \
  --csv /tmp/otos_linear.csv \
  --out /tmp/otos_linear.json
```

The tool uses the straight displacement between the first and last poses by default. Integrated path length can increase when there is lateral drift or heading error. Check the final lateral position and heading as well as the scalar, then repeat the measurement with the candidate value applied before using it in a driving run.

### Floor-sensor profiles for the competition application

Measure the projected centre of each optical window relative to the rear-axle midpoint with the car on its tyres. Use metres, with forward and left positive. Align the chassis with a marked straight, move it by hand in the forward direction and use the sensor's reported direction to check the mounting angle. After applying the angle, forward travel should be positive and repeat with little lateral drift. Pivot about the axle midpoint to check that a rotation does not appear as translation there. Record the mount's `offset_x_m`, `offset_y_m` and signed `offset_h_deg`, then measure `angular_scalar` and `linear_scalar` as above. Use `rear_axle_midpoint` as the JSON `reference`. The [v50 profile](../../src/competition/tools/measurement/profiles/otos-spare-h20-r180-straight-cal-v50.json) shows the file format and describes its measured installation.

The manual calibration suite uses bus 1. To measure the secondary independently, leave it mounted, power down and connect only its cable to the bus 1 connector for the manual calibration. Power down again and restore the separate adapters before previewing both sensors.

Use `--primary-profile PATH` on `src/competition/commission.py check`, `preview` and `field` to apply the primary calibration. For two sensors, add the adapter number with `--secondary-bus N` and the calibrated secondary file with `--secondary-profile PATH`. Without that second file, the motion process mirrors the selected primary position and heading and sets the secondary scales to one. With the actuators disconnected, check both source identities in the preview before running under the calibrated configuration.

Useful options:

| Option | Use |
| --- | --- |
| `--rate` | OTOS sample rate. |
| `--calibrate-imu` | Calibrate OTOS IMU at start while robot is perfectly still. |
| `--no-reset` | Do not reset tracking. Useful only for specific diagnostics. |
| `--csv` | Save raw samples. |
| `--out` | Save computed scalar/result JSON. |

## DriveBase speed calibration

Modes:

- `duty-sweep`: direct duty tests.
- `speed-sweep`: closed-loop speed target tests.
- `both`: duty and speed sweep.

The suite defaults to unit OTOS scalars and zero mounting offsets. Pass the validation-build values explicitly to match the main program. Use a clear lane with room to brake beyond both endpoints. The default repositioning leg uses 70% duty even when the selected measurement duty is lower.

Basic speed sweep:

```bash
python3 src/previous-version/src/tests/drivebase_speed_calibration_suite.py speed-sweep \
  --directions both \
  --distance-m 2.0 \
  --speeds 0.2,0.4,0.6,0.8,1.0 \
  --repeat 1 \
  --linear-scalar 1.028 \
  --angular-scalar 0.99582 \
  --otos-offset-x 0.1261 \
  --otos-offset-y -0.0161 \
  --otos-offset-h 181
```

Duty sweep:

```bash
python3 src/previous-version/src/tests/drivebase_speed_calibration_suite.py duty-sweep \
  --directions both \
  --distance-m 2.0 \
  --duties 0.2,0.3,0.4,0.5,0.6,0.8,1.0 \
  --linear-scalar 1.028 \
  --angular-scalar 0.99582 \
  --otos-offset-x 0.1261 \
  --otos-offset-y -0.0161 \
  --otos-offset-h 181
```

For speed-dependent OTOS scale, record stationary LiDAR observations at both ends of each measured leg. The capture and analysis commands below use the same output directory.

```bash
calibration_dir=$(mktemp -d /tmp/carltron-speed-cal.XXXXXX)
python3 src/previous-version/src/tests/drivebase_speed_calibration_suite.py speed-sweep \
  --directions both \
  --distance-m 2.0 \
  --speeds 0.2,0.3,0.4,0.5,0.6,0.8,1.0 \
  --linear-scalar 1.028 \
  --angular-scalar 0.99582 \
  --otos-offset-x 0.1261 \
  --otos-offset-y -0.0161 \
  --otos-offset-h 181 \
  --lidar-endpoint-capture \
  --output "$calibration_dir/drive.csv"
```

Open the endpoint index and use Manual Alignment to align the captured endpoints against the field walls. Save the alignment next to the index. On another machine, copy the CSV, index, and referenced NPZ chunks together and set `calibration_dir` to their directory.

```bash
python3 src/previous-version/src/tests/lidar_deskew_viewer.py \
  "$calibration_dir/drive_lidar_endpoint_index.json" \
  --port 8765
```

After saving the alignment, run the analysis. The analyzer reads `drive_lidar_endpoint_index_manual_alignment.json` beside the index by default. Use `--annotations` if you saved it elsewhere. The command writes CSV and JSON. With Matplotlib available, omit `--no-plot` to include a PNG.

```bash
python3 src/previous-version/src/tests/analyze_otos_speed_scale_calibration.py \
  "$calibration_dir/drive.csv" \
  "$calibration_dir/drive_lidar_endpoint_index.json" \
  --no-plot
```

Key drivebase speed suite defaults:

| Option | Default | Use |
| --- | ---: | --- |
| `--directions` | `both` | Forward/reverse/both measurements. |
| `--distance-m` | `2.0` | Endpoint distance. |
| `--repeat` | `1` | Repetitions per value. |
| `--reposition-duty` | `0.7` | Direct duty for non-measurement reposition legs. |
| `--heading-hold` | on | Keeps initial heading during legs. |
| `--lateral-hold` | on | Gentle lane centering. |
| `--sample-period-s` | `0.02` | CSV/log sample period. |
| `--max-lateral-m` | `0.3` | Abort if lateral drift exceeds this. |
| `--max-heading-error-deg` | `35.0` | Abort if heading error exceeds this. |
| `--lidar-endpoint-capture` | off | Capture stationary LiDAR scans at endpoints. |

If a calibration run keeps drifting laterally, reduce speed/duty first and verify heading/lateral hold signs before assuming the drivebase is bad.

## Steering centre calibration

Use this suite when the robot consistently drifts left or right with a straight steering command. It drives at the same speed for each candidate so that the trim values can be compared.

```bash
python3 src/previous-version/src/tests/drivebase_steering_center_suite.py \
  --trims=-0.04,-0.02,0.0,0.02,0.04 \
  --speed 0.12 \
  --duration-s 2.5 \
  --repeat 1
```

## DriveBase creep tests

Modes:

- `straight`
- `circle`
- `reverse`
- `hold`

Example straight low-speed check:

```bash
python3 src/previous-version/src/tests/drivebase_creep_suite.py straight \
  --speeds 0.05,0.08,0.10,0.12 \
  --duration-s 2.0 \
  --pause-s 1.0
```

Example repeated hold:

```bash
python3 src/previous-version/src/tests/drivebase_creep_suite.py hold \
  --speed 0.08 \
  --hold-repeats 5
```

Use this for low-speed drive behavior, breakaway/creep diagnostics, and checking whether the speed controller still moves cleanly at very low speeds.

## Logs From Calibration

Typical outputs:

- `/tmp/drivebase_speed_cal_<timestamp>.csv`
- `/tmp/drivebase_speed_cal_<timestamp>_lidar_endpoint_index.json`
- `/tmp/drivebase_steering_center_<timestamp>.csv`
- `/tmp/drivebase_creep_<timestamp>.csv`

Keep the calibration CSV, endpoint index, NPZ chunks and saved manual alignment together.
