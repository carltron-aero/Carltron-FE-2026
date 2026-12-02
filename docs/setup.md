# 12. Software installation and startup

[Engineering journal · Contents](../README.md#journal-contents)

The Raspberry Pi 5 runs Ubuntu 24.04, Python 3.12 and ROS 2 Jazzy. We chose Ubuntu for ROS 2 driver support and Python so we could iterate in a language the team already used. The packaged field build gives the LiDAR its own ROS 2 subscriber process so localisation can receive scans independently of planning and camera work. To reproduce a recorded drive, match the source and launch settings before changing the device setup. A change in the scan timestamp changes where the estimator places the wall points on the moving car. [Device setup](#devices-and-services-on-the-prepared-pi) · [Recorded startup options](#checking-a-recorded-launch-configuration)

## Source and build reference

Start with the [vehicle bill of materials](components.md) and the [assembly guide](operations/chassis-assembly.md). The release notes identify the journal, CAD, wiring and software as one edition. The table below shows which build and settings answer each reproduction question. [Release notes and file check](../RELEASE.md)

| If you want to reproduce | Start here | Configuration that matters |
| --- | --- | --- |
| The west-bay timing drives | [Competition source, manifest and field results](../src/competition/) | The launcher used the current motor's Drive/Brake model, a 0.90 m/s maximum request and a 40% forward duty ceiling. Encoder acquisition was off. The fixed-course trials measure drivetrain and controller timing. |
| The parked-clearance calculation from run 2225a | [Recorded controller and optical measurements](testing/field-2225a/) | The calculation places the body outline at each camera's estimate of the stopped rear-axle position. |
| The 105-drive live-sign campaign | [Original-motor source](../src/previous-version/) and [recorded launch arguments](testing/REPRODUCING.md#matching-the-validation-settings) | The car detected live signs and parked perpendicular to the wall. The saved launch arguments identify each run's controller settings. |

## Checks without robot hardware

From the repository root on a desktop with Python 3.12, run the short evidence check with no extra packages. It recounts the Obstacle campaign finishes, reads the field command log, exercises the parking rest check and verifies the competition source. [Reproduction guide and expected output](../REPRODUCE.md)

```bash
python3 tools/experiments/reproduce.py
```

For the full numerical export, run `python3 tools/experiments/journal_results.py`. To exercise the colour classifier separately, install NumPy and OpenCV and run `python3 -m src.tests.cammanager_classifier_synthetic`. It supplies synthetic frames and a substitute camera binding.

| To inspect | Tool and input |
| --- | --- |
| Why a corner enters the next lane early or late | Use the [corner waypoint editor](testing/REPRODUCING.md#editing-a-corner-transition) with a copy of the archived JSON. It shows the entry and exit lanes while the positions and headings are edited. |
| Whether floor odometry loses distance or a sweep is distorted | Use the [LiDAR diagnostic viewer](operations/calibration-and-test-suites.md#drivebase-speed-calibration) with a saved scan index and its NPZ chunks. Review the wall alignment and save it alongside the recording. |
| Which camera or estimator contributed a position difference | Open the [Optical Motion Tracking replay](tracking/USAGE.md#replaying-the-included-example) on the included worked example. It pairs the trajectories with the actual frame times and detection status. |
| How a late obstacle decision changes the next three passes | Inspect the [closed-loop mission model and replay](../models/simulink/full-mission/) and compare side and body clearance at each crossing. |

## Devices and services on the prepared Pi

| Interface | Prepared Pi configuration | What to check |
| --- | --- | --- |
| RPLIDAR S3 | `rplidar.service` starts a local Slamtec ROS 2 build. The S3 uses `/dev/ttyAMA0` at 1,000,000 baud, DenseBoost, angle compensation enabled and frame `laser`. The local driver sets the default scan frequency to 15 Hz. | Confirm `sensor_msgs/msg/LaserScan` on `/scan` and check its observed rate. If the driver changes, recheck the scan timing before reusing the earlier timestamp correction settings. |
| IMX219 | Camera on CAM0 with local libcamera build `fe601eb6` and libpisp 1.3.0. The program requests a 1100 × 1100 YUV420 stream and uses the installed IMX219 tuning profile. | Check which Python binding the interpreter resolves. The prepared machine has both a distro package and a local build under `/usr/local`. The [Raspberry Pi camera guide](https://www.raspberrypi.com/documentation/accessories/camera-software.html) documents the PiSP pipeline build. |
| OTOS and GPIO inputs | The primary floor sensor uses I²C bus 1 at 400 kHz. The secondary uses a [separate I²C adapter](../config/pi5/#second-otos). The encoder uses RP1 GPIO20 and GPIO21. The physical start input uses GPIO4, active low with a pull-up. The original-motor build uses `/dev/gpiochip4` for these lines. | Check device access as the robot user. Confirm the GPIO controller behind the device path before applying the [connector mapping](../schemes/README.md#board-connections-and-software-settings) to another installation. |
| Steering, lights and motor | The local `pwm-pi5` overlay binds GPIO12, 13, 18 and 19 to RP1 PWM0. `setup-pwm.service` exports the four channels on `pwmchip0` with group access for `pwm`. | Check that the robot user can write to `duty_cycle` for channels 0–3. The [PWM module](../src/previous-version/src/prod/robot_core/hw_pwm.py#L6) gives the assigned output and frequency for each channel. |

The serial port and 15 Hz settings come from the LiDAR setup. In the version used in the earlier wall-spacing replay, the estimator adds 34 ms to the ROS scan message's timestamp and reverses the beam order. The packaged receiver converts the scan's start time to the Pi's monotonic clock, the clock also used for the odometry samples. It uses the interval between beams to recover each beam's measurement time and assigns the wall fit to the middle of that sweep. Match the timing convention to the software version you are reproducing. [LiDAR setup](../config/pi5/#lidar-driver) · [Beam-order experiment](testing/lidar-motion.md)

## Python environment

The prepared Pi uses a virtual environment with system packages visible. Its launcher sources ROS Jazzy and puts the local camera build ahead of the Ubuntu copy. Start from the repository root after building the [platform dependencies and installing the pinned wheels](../config/pi5/#from-an-empty-sd-card).

```bash
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
export PYTHONPATH="/usr/local/lib/python3/dist-packages:/usr/local/lib/python3.12/dist-packages:/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="/usr/local/lib/aarch64-linux-gnu:/usr/local/lib:/usr/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

The camera paths above match the archived AArch64 build. Keep this environment active for the binding check and application commands.

The recorded Pi environment uses Python 3.12.3 on kernel `6.8.0-1052-raspi`, with gpiod 2.4.2, sparkfun-qwiic-otos 2.0.0, sparkfun-qwiic-i2c 2.0.0 and smbus2 0.6.1. Ubuntu supplies NumPy 1.26.4 and GPIO Zero 2.0.1. ROS Jazzy and the local camera build supply their own bindings.

## Checking the sensors before driving

For the initial bench check, leave the drive motor and steering servo disconnected and stop any existing application instance. If a LiDAR service already publishes `/scan`, keep it running. On a fresh Pi, start the UART driver in a separate terminal before launching the preview. In the application terminal, load ROS and the Python environment and work from the repository root. The application user needs access to the serial and I²C devices. [Start the LiDAR driver](../config/pi5/#lidar-driver)

```bash
python3 --version
python3 -c "import numpy, cv2, qwiic_otos, rclpy, libcamera, gpiod; print(libcamera.__file__)"
ros2 topic info /scan --verbose
ros2 topic hz /scan
```

Start the competition application with the live-field profile and motor output disabled. This runs the same perception and localisation processes used by that profile on the field. Open `http://127.0.0.1:8080/debug` locally on the Pi.

```bash
python3 src/competition/commission.py preview
```

| Interface | What to see before reconnecting the actuators |
| --- | --- |
| LiDAR | `/scan` publishes steadily. The prepared 15 Hz driver delivered 23 distinct sweeps at 15.01 Hz in the stationary sensor check. |
| Colour camera | The live preview updates and shows the fisheye ring. The stationary check captured three distinct frames while the other sensors also supplied data. |
| Primary floor sensor | Position and heading respond when the car is moved by hand. With the car stationary, the ten recorded speed samples stayed below 0.5 mm/s. |
| Start switch | In the physical input mode, inactive reads `gpio=1` and active reads `gpio=0`. Return it to inactive after checking it. |

For the revised or a rebuilt nose, pass `--primary-profile PATH` with the [measured mount and scale values](operations/calibration-and-test-suites.md#floor-sensor-profiles-for-the-competition-application). The packaged default is the v50 profile from the west-bay timing runs. Add `--secondary-bus N` for the second sensor, using its Linux adapter number from the [wiring check](../config/pi5/#second-otos). Without a `--secondary-profile PATH` override, the application mirrors the selected primary position and heading and uses unit scale for the secondary. The console reports which stream qualified. Stop the preview and power the car down before reconnecting either actuator. [Stationary sensor record](testing/data/stationary-sensors-2026-11-23.json)

### Checking a recorded launch configuration

A saved list of startup options only records the values a run supplied explicitly. The rest come from the defaults in that particular source revision. For one of our recorded sign passes, the same arguments produce a 0.72 m/s corner limit in the campaign build and 0.89 m/s in the later build. The later service also added `--navigation-party-mode` at launch. Use the campaign parser with the saved arguments when reproducing the Obstacle campaign. [Recorded options](testing/REPRODUCING.md#matching-the-validation-settings) · [Resolved settings compared](testing/REPRODUCING.md#comparing-launch-defaults-across-builds)

The [recorded pillar passage](testing/obstacle-decision.md) uses the campaign runner and the launch data distributed with this journal. From the root of this journal checkout, set `CAMPAIGN_CHECKOUT` to the directory containing the [campaign source at revision 8de7b26](https://github.com/carltron-aero/Carltron-FE-2026/tree/8de7b26e218774c835904f282e59f043ab907d02). The command loads the data here and starts the runner in that directory with drive control disabled. Keep the motor and servo disconnected as above.

```bash
CAMPAIGN_CHECKOUT="$HOME/carltron-campaign"
python3 - "$PWD/docs/testing/data/june-validation-configurations.json" "$CAMPAIGN_CHECKOUT" <<'PY'
import json
import os
import sys
from pathlib import Path

data_path = Path(sys.argv[1]).resolve(strict=True)
campaign_root = Path(sys.argv[2]).resolve(strict=True)
runner = campaign_root / 'src/tests/perception_web_test.py'
data = json.loads(data_path.read_bytes())
by_run = {entry['run_id']: entry['arguments'] for entry in data['runs']}
by_args = {entry['id']: entry['argv'] for entry in data['argument_lists']}
argv = by_args[by_run['2026-06-14_17-52-09']]
os.chdir(campaign_root)
os.execv(sys.executable, [sys.executable, str(runner), *argv,
                          '--no-drive-control', '--host', '127.0.0.1',
                          '--web-debug', '--camera-web-debug'])
PY
```

This startup checks the selected flags and sensor interfaces. The live driver timing, the placement and the obstacle arrangement determine what those sensors observe.

## Running the original-motor application

On the prepared Pi, `setup-pwm.service` prepares output permissions, `rplidar.service` publishes scans and `midcmbfol.service` starts the application. The recorded automatic startup passed `--navigation-party-mode`. The manual command below uses the original-motor application defaults, with that option off. To repeat an earlier test, check the `argv` in its run manifest and use the matching source revision.

For a manual test, stop `midcmbfol.service`, leave the LiDAR driver running and enter the repository root in the prepared environment. Start with the wheels lifted.

```bash
sudo systemctl stop midcmbfol.service
source /opt/ros/jazzy/setup.bash
python3 src/previous-version/src/tests/perception_web_test.py
```

DriveBase control is enabled by default, with the physical start/deadman input gating motion. Check the start input, motor neutral, steering limits and process shutdown before ground testing. The [calibration procedures](operations/calibration-and-test-suites.md) cover OTOS heading and scale, steering centre and drivetrain response.

The [systemd examples](../config/pi5/#optional-systemd-setup-on-a-separate-pi) give the startup sequence for a separate Pi with configurable paths.

## Competition configuration

The [combined application](../src/competition/current/) uses one launcher for Open and Obstacle and can be supervised by the dedicated systemd unit. The live-field procedure below exercises the earlier commissioning adapter. Its saved launch settings remain useful for reproducing the associated experiments.

### Commissioning on a live field

The [live-field launcher](../src/competition/commission.py) uses the current-motor profile and a 0.90 m/s command ceiling. It keeps the physical start input, automatic mode and direction detection, onboard sign observations and the 60 ms command watchdog. Run `python3 src/competition/commission.py check` with the calibration arguments you intend to use. It needs NumPy and prints the resolved settings without opening devices. Check that preview reports `drive_enabled: false` and field reports `start_source: physical`, `start_gate: true`, automatic mode and direction, and `virtual_signs: false`. Pass the same calibration arguments to `preview` and `field`.

After the raised-wheel checks in [assembly](operations/chassis-assembly.md#first-powered-checks), use a local Pi terminal and [check that Wi-Fi and Bluetooth are blocked](operations/runbook.md#competition-and-development-radio-modes). The official-run profile checks this at startup. Start `python3 src/competition/commission.py field` in that foreground terminal for a supervised field check. Keep the main power switch accessible. In an empty Open layout, confirm that the car detects the direction, completes three laps and stops in the finish section. In an Obstacle layout, start in the bay with physical red and green traffic signs. Check the passing side at every sign, the three lap crossings and the parked footprint inside the bay.

Keep the timestamped `logs/<run-id>/run_manifest.json` from the repository root with the field layout. It records the launch arguments, the active camera offset, the effective floor-sensor settings and the SHA-256 of a supplied primary profile. Record the observed start, passing sides and finish alongside the layout in the [FE Test Suite](https://carltron-aero.github.io/fe-test-suite/).

The [Surprise Rule procedure](../src/competition/sign-detector/#prepare-the-pi-and-check-the-profile) adds the two calibrated depth feeds to this same launch sequence. Its local sign profile record identifies the detector binary and calibration used for the run.

The packaged field profile uses the conservative Open line. The adaptive option chooses between the inside and outside lines using the corridor measurements. [Open route logic](driving-strategy.md#open-challenge-corridor) · [Open profile settings](operations/main-script-flags.md#open-challenge)

### Repeating the unloaded west-bay trial

Use the current motor and the single-sensor [v50 mount profile](../src/competition/tools/measurement/profiles/otos-spare-h20-r180-straight-cal-v50.json) for this comparison. Clear the lanes of physical signs. This test supplies four sign slots to the planner and uses onboard wall observations to track the car. Position the rear-axle midpoint in the bottom bay at about (1.725, 0.115) m in mat coordinates, with the nose toward increasing X. The start window is X = 1.665–1.785 m, Y = 0.070–0.165 m and heading within 12° of the bottom straight. [Field coordinates](testing/REPRODUCING.md#coordinates-and-timing) · [Saved sign slots and start bounds](../src/competition/tools/measurement/competition_integration_run.py)

After the [stationary sensor checks](#checking-the-sensors-before-driving), use the same Pi environment for the field profile check. From the repository root, run:

```bash
python3 src/competition/run_west_bay.py stationary
```

The stationary profile inhibits propulsion and leaves out the extra image and depth workloads. Check for `stationary_qualified: true` in its `completion.json`. Stop the preview and power down before reconnecting the actuators. Confirm the field is clear before running `python3 src/competition/run_west_bay.py run` from the foreground Pi terminal. In this experiment the supervisor can authorise movement as soon as the stationary pose qualifies. Keep the main power switch accessible. Ctrl+C stops the trial. Look for three laps and `parked: true`. The original unloaded condition requested 0.90 m/s, used an upper motor duty of 40% and parked in 46.24 s. [West-bay settings and results](testing/international-integration.md#timing-on-the-moving-car)

The west-bay runner separates the planner and motion workloads using four CPU cores and a delegated `systemd` CPU controller. On a replacement Pi, check the session before running the archived profile. `stat -fc %T /sys/fs/cgroup` should return `cgroup2fs`, `taskset -pc $$` should allow CPUs 0–3, and `systemd-run --user --scope -p Delegate=cpu true` should succeed. For each attempt, look under `src/competition/integration-runs/west-bay-*/west-bay/` for `completion.json`. If a startup check fails, read `console.log` and `settings.json` for the same attempt before changing the profile. [CPU allocation in the archived launcher](../src/competition/run_clean_pair.py)

The [original paired launcher](../src/competition/run_clean_pair.py) also runs the loaded condition. That condition uses the image and depth workloads from the original experiment fixture set.

For the current mirrored floor-sensor installation, the competition motion process accepts a separate bus number and calibration for the secondary floor sensor. The [dual-OTOS settings](../src/competition/#dual-floor-odometry) describe the startup option and the stationary check for both streams.

For an autonomous scoring run, verify that Wi-Fi and Bluetooth are blocked before placing the car. The [archived radio helpers](../config/pi5/#restoring-the-radio-controls) reproduce the prepared Pi’s separation between radio control and application startup. The [runbook](operations/runbook.md#competition-and-development-radio-modes) gives the local-console checks for both the current state and the next boot.

[Continue in the journal · Vehicle bill of materials](../README.md#vehicle-bill-of-materials)
