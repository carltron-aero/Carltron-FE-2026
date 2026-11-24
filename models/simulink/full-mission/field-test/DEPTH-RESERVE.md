# Depth as an early range observation

The archived robot uses LiDAR to nominate an obstacle slot and the onboard fisheye to establish its colour. A late LiDAR sighting leaves less space for the car to slow down while it waits for the colour. The depth experiment asks whether a second range observation can start slowing sooner. The camera and the existing planner still decide the passage side.

## Physical measurements

The recorded module is the DFRobot SEN0581, also documented as the Sipeed MaixSense-A010. We verified the original file hashes and packet checksums for **3,238 frames across six sessions**. Three sessions supplied the host arrival model. We kept the remaining 1,282 frames from separate sessions to check how that model could differ under other conditions. Across the six recordings, per-session median USB arrival intervals ran from **58.7 to 65.9 ms**. One session included a gap of about **2.64 s** spanning exposure-mode changes. Median valid-code occupancy ranged from about **31% to 63%** across sessions. USB arrival is the available timing reference. The bench logs leave optical acquisition delay and mounted extrinsics open. [Session checks, counts and source hashes](results/depth-recordings.json) · [Manufacturer specification](https://www.dfrobot.com/product-2741.html)

The 100 × 100 model uses the vendor field of view, minimum and maximum ranges, and nonlinear UNIT=0 coding. It casts individual rays against the mat, depth-visible walls and pillar faces. It draws inter-frame intervals from the measured host distributions. Mount height, forward offset, tilt, exposure-to-arrival delay and pixel loss are explicit test assumptions. The recorded frame in the figure shows how small the physical pillar silhouettes can be and how many cells can have no valid range. The simulated frame tests clear and fully obscured cases. The packet data does not yet justify a fitted model of the sensor's reflectivity, edge artefacts or height accuracy. [Sensor model](camera/depth_sensor.py) · [Timing and geometry parameters](camera/depth_profile.json) · [Range encoding](https://wiki.sipeed.com/hardware/en/maixsense/maixsense-a010/at_command_en.html)

The [frame ledger](results/depth-frame-ledger.csv) provides relative USB arrival times and the count of valid codes in every frame. The [uncompressed-code examples](results/depth-bench-maps.npz) preserve the physical depth maps used to illustrate small targets and floor effects.

## Simulink test

The observation looks for a compact elevated cluster ahead of the chassis after removing points close to mapped walls. Two consecutive compatible frames qualify a range. Stale and absent returns contribute no range. The result can feed the Simulink stopping-reserve block, which sets a speed cap from the available distance, delay and braking assumptions.

![Measured depth frame, simulated range image, and the native speed requests compared near first sight](depth-reserve.png)

All three runs use the same four pillars and deliberately delay the first pillar's LiDAR sighting. The LiDAR-only run computed its first cap at **7.30 s**. The depth arm had a qualified reading at **6.75 s** and first applied the cap at **7.20 s**, **100 ms** earlier than the LiDAR-only run. All three ran three laps, crossed **12/12** pillars on the correct side and parked. The closest chassis gap to the first pillar was about **101 mm** in both usable-sensor runs. With every depth pixel invalid, the native trajectory was byte-for-byte identical to LiDAR only. The earlier cap is an observed control outcome in the model. Demonstrating a clearance or completion benefit requires additional conditions and a mounted reference test. [Per-case scores](results/depth-mission-scores.json)

## Reproduce

Open the parent `full-mission` directory in MATLAB R2026b and use in-process Python with NumPy and OpenCV.

```matlab
environment = pyenv;
root = fullfile(pwd,"field-test");
p = readmatrix(fullfile(root,"results","parameters.csv"));
runMissionLab(environment.Executable,fullfile(tempdir,"carltron-depth"), ...
    fullfile(root,"depth-cases.json"),p,true);
```

The native `report.json` records qualified depth observations, map samples and how often a depth range was selected. The `trajectory.csv` contains the applied cap. [Native depth and holdout outputs](results/depth-and-holdout-native.zip) · [Native mission and simulator instructions](SENSOR-MISSION.md#reproduce)
