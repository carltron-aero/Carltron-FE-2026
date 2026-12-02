# International Final competition code

Start with the [combined competition runtime](current/) for the current boot and foreground profile. The adapter below reproduces the earlier commissioning and matched field experiments.

The [release notes](../../RELEASE.md) identify this export, its journal and the files needed to build the car. The [live-field launcher](commission.py) starts the onboard application with automatic mode and direction detection and a physical start input. The [mission entry point](src/tests/perception_web_test.py) runs the [onboard application](src/prod/robot_core/), including the optional second floor sensor.

The west-bay timing experiment holds the obstacle map and route settings fixed while the Pi runs position estimation, steering, speed control and parking. The [experiment launcher](run_clean_pair.py) records its single-sensor settings separately from the live-field launcher.

| Where to look | What ran on the car |
| --- | --- |
| [Field configuration](tools/measurement/competition_integration_run.py) and [launcher](run_clean_pair.py) | The launcher selected the bay start, a 0.90 m/s maximum request and 100 Hz actuation. It disabled encoder feedback, the external tracking connection and raw recording. |
| [Motion process](src/prod/robot_core/motion_process.py) and [drive outputs](src/prod/robot_core/drivebase.py) | The motion process owns the motor and steering outputs. An unrenewed drive command expires after 60 ms. |
| [LiDAR receiver](src/prod/robot_core/lidar_source_process.py) and [localisation process](src/prod/robot_core/localization_process.py) | Wall observations correct the estimate used at steering. The elapsed time since the accepted scan midpoint governs the 200 ms coast and 300 ms brake thresholds. |
| [Navigation](src/prod/robot_core/navigation_global.py) and [parking](src/prod/robot_core/competition_parking.py) | Navigation hands the position reached on the third lap to the parallel-parking controller. The timing runs recorded a first-attempt parallel park. |

The [two field records](field-results.json) preserve the individual run IDs, settings, elapsed times, timing distributions and completion flags. To verify these source files against our manifest, run `python3 src/competition/verify.py` from the repository root. This check runs on a desktop without robot hardware.

The [field source manifest](source-manifest.json) records the deployment archive and its source inventory by SHA-256. The [dual-OTOS manifest](dual-otos-manifest.json) identifies the files added or updated since that build. The LiDAR profile retains its coefficients and source-data hashes. The export contains the field launcher and its source. The operating system, ROS and camera bindings are supplied by the prepared Pi installation. Replaying the additional processor load requires the camera and depth inputs used by its separate worker.

### Dual floor odometry

On a prepared Pi with both [I²C buses configured](../../config/pi5/#second-otos), add `--secondary-otos-bus N` to the competition motion-process arguments, where `N` is the secondary Linux adapter number. The primary stays on bus 1. Calibrate each device's gyroscope while stationary before driving. By default the application reflects the primary mount across the chassis centreline and uses unit scale factors for the secondary. To use the secondary's own calibration, add `--secondary-otos-profile PATH`. Its JSON fields are `reference` (`rear_axle_midpoint`), `offset_x_m`, `offset_y_m`, `offset_h_deg`, `linear_scalar` and `angular_scalar`. Positive offsets are forward and left. Use the same signed angular convention as the primary OTOS profile.

Both readers feed the same motion process. It combines qualified measurements at the rear axle and can switch to a single qualified reader without resetting the estimate. Watch the `OTOS motion source` messages during a stationary check to confirm both devices are supplying motion. A run using the original launch settings continues to use one OTOS. [Sensor combination and protective stops](../../docs/architecture.md#two-floor-sensors-at-one-reference-point)

### Checking the field build off the robot

Run these checks from the repository root with Python 3.12. The first two verify the source and exercise the west-bay launcher with a simulated runner. Install NumPy for the commissioning parser and the estimator checks.

```sh
python -B src/competition/verify.py
python -B -m unittest discover -s src/competition -p test_run_west_bay.py
python -B src/competition/commission.py check
python -B -m unittest discover -s src/competition -p test_commission.py
python -B src/competition/check_map_support.py
```

The estimator check keeps a qualified relative estimate at 199 ms, signals coasting at 200 ms, brakes when map support reaches 300 ms and accepts the next fresh map. The archived [transport suite](src/tests/competition_localization_transport_test.py) includes separate checks of the receiver, queue and reseed paths. The subprocess delivery test on Windows can finish with nine of ten samples received.

The archive also contains the original simulation fixtures. The [international simulation](src/tests/competition_international_simulation.py) expects a travel-distance transition at 210 ms. The [parking simulation](src/tests/competition_parking_simulation.py) expects a numerical 0.35 m/s target in several coast cases and includes two incomplete fixtures. The deployed estimator signals coasting separately to the motion controller. Use the estimator check above for that behaviour.

The [installation chapter](../../docs/setup.md) describes the hardware interfaces and distinguishes this build from the [original-motor application](../previous-version/) used to interpret the 105-run campaign.

The [unloaded west-bay procedure](../../docs/setup.md#repeating-the-unloaded-west-bay-trial) uses a separate entry point for one stationary check or one supervised drive. It calls the archived launcher without the added load workers, so the test needs no external capture service, image fixture or depth fixture.

The [Pi installation](../../config/pi5/#from-an-empty-sd-card) and [live-field commissioning profile](../../docs/setup.md#commissioning-on-a-live-field) use this packaged source. The launcher uses the physical start input and the automatic Open/Obstacle classifier. Its preview inhibits the drive, and its desktop check resolves the arguments without opening devices.

### Height-qualified sign decisions

The `--surprise-rule` commissioning option connects the [onboard sign detector](sign-detector/) to the same automatic startup, motion controller and parking sequence. The detector uses two SEN0581 range images, a fisheye image and the pose from the matching accepted LiDAR sweep. A joint height, colour and slot decision reaches the route planner through the [live sign handoff](src/prod/robot_core/live_signs.py). A qualified 50 or 150 mm sign reverses the visible colour. A 100 mm sign retains it. A detected sign with ambiguous evidence stays unresolved. If the input stream loses freshness, the controller brakes and can resume when qualified input returns.

The [sign bridge checks](test_live_signs.py) exercise height inversion, a slot conflict and recovery from stale inputs. The [physical validation campaign](../../docs/testing/german-final.md) covers the physical switch, autonomous direction selection and live colour on standard-height signs. The live height detector's [moving tests](../../docs/testing/international-integration.md#live-height-and-colour-during-driving) cover the passing decisions. The complete commissioning profile awaits a physical run from the start input through parking between dividers.
