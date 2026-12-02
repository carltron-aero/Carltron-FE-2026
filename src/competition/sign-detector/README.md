# Live height and colour detector

The LiDAR sweep can pass over a 50 mm sign. The two SEN0581 range images look across the floor in front of the car and provide height evidence even when that happens. The detector associates observations with geometric sign slots using the time-matched onboard pose. The fisheye image supplies colour at the associated slot. The shipped calibration describes the camera and floor geometry. Occupancy and colour are determined from sensor observations during the drive.

The worker delivers qualified slot, colour and height decisions to the competition planner over a bounded local mailbox. The planner uses the visible colour at 100 mm and the opposite colour at 50 or 150 mm. A fresh set of RGB, left and right depth, and LiDAR inputs is required to keep driving in this profile. Neither the detector nor the planner needs a network connection.

## Prepare the Pi and check the profile

Use the prepared [Pi installation](../../../config/pi5/) with OpenCV, NumPy and the existing ROS and libcamera bindings. Install Ubuntu's serial library with `sudo apt install python3-serial`. Before starting the profile, build the detector's native range and colour kernels from the repository root with GCC's C++17 compiler.

```sh
g++ -O3 -std=c++17 -ffp-contract=off -shared -fPIC \
    src/competition/sign-detector/tools/measurement/obstacle_bench/native_slot_kernels.cpp \
    -o src/competition/sign-detector/native-slot-kernels.so
```

Identify the two modules using `ls -l /dev/serial/by-path/` and match each path to the physical left or right module. On the Pi, load the [application environment](../../../docs/setup.md#python-environment) and leave the LiDAR driver publishing. Run these commands from the repository root in Bash. Use the same argument array for all three stages so the checked calibration and device order carry over to the field launch. Add any [car-specific floor-sensor settings](../../../docs/setup.md#checking-the-sensors-before-driving) to the array before the first check.

```bash
read -r -p 'Left depth device path: ' LEFT_DEPTH
read -r -p 'Right depth device path: ' RIGHT_DEPTH
SURPRISE=(--surprise-rule --depth-left "$LEFT_DEPTH" --depth-right "$RIGHT_DEPTH")
python3 -B src/competition/verify.py
python3 -B src/competition/commission.py check "${SURPRISE[@]}"
```

The check prints the two launch modes, the calibration fingerprint and the competition source inventory fingerprints. Field mode must report `start_source: physical`, `start_gate: true`, automatic mode and direction, and `virtual_signs: false`. With both actuators disconnected, start the motor-inhibited preview.

```bash
python3 -B src/competition/commission.py preview "${SURPRISE[@]}"
```

Check the camera, scans and floor odometry on the local preview. The detector checks the range unit on both modules and reopens a module after a serial interruption. After the [raised-wheel checks](../../../docs/operations/chassis-assembly.md#first-powered-checks) and the [radio check](../../../docs/operations/runbook.md#competition-and-development-radio-modes), use the foreground Pi terminal to start the field profile.

```bash
python3 -B src/competition/commission.py field "${SURPRISE[@]}"
```

The car waits for the physical switch. The onboard classifier identifies the initial field geometry and direction, and the Obstacle planner uses fresh height and colour evidence during the drive. Each launch writes `sign-profile.json` alongside its run manifest with the source inventory, calibration and compiled detector fingerprints. These identify the setup to which a field result belongs. The [competition runtime overview](../README.md#height-qualified-sign-decisions) links to the field evidence.
