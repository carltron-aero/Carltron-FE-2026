# Closed-loop field simulation

The car starts inside the parking bay, drives three laps past the traffic pillars and parks. At every steering tick, the next path depends on what the controller currently knows about its position and the obstacles ahead. We model that dependency through the full drive and score every pillar crossing as well as the final stop.

![The field, simulated fisheye frame and ray-cast LiDAR returns on the same timeline](sensor-mission.png)

[Open the full-mission replay](mission-replay.html) from the downloaded folder. The view can play all the way to the final parking position, compare both timeout policies on one clock, and replay the seeded courses and alignment cases.

The [local layout editor](LOCAL-LAYOUT.md) computes a new native Simulink mission from positions and colours placed in the browser. The [depth experiment](DEPTH-RESERVE.md) adds a SEN0581 range image and uses a qualified return to feed the stopping reserve.

## Vehicle, sensors and controller

The [native Simulink model](results/carltron_sensor_mission.slx) integrates the vehicle at 100 Hz. We fitted its forward response to two physical runs. During the laps, the largest error at a corresponding point on the outline after one second fell from 146 to 56 mm across eight later drives, using the median of the eight run medians. The same fit made the parking forecasts worse. The model switches to the previous vehicle response for departure and parking. [Physical forecast comparison and data](README.md#testing-the-simulated-vehicle-against-a-physical-bend)

The virtual field contains the outer boundary, the solid central island, the parking walls and the chosen pillar layout. The scanner casts 1,080 planar rays every 70 ms at the mounting offset. Each ray returns the nearest surface. The scenario adds range noise, occasional missing beams and a fixed delivery latency. The estimator starts at the known bay pose. It integrates the vehicle’s simulated body increments with prescribed odometry scale and gyro drift. When a ray scan arrives, the estimator aligns near-wall returns at acquisition time and propagates the correction to the current steering tick. The planner receives this estimate and the simulated speed. The true moving pose stays in the scene and the scorer.

The archived slot detector uses the transformed returns to identify a potential pillar. The calibrated renderer projects the visible field and pillars into a native-size fisheye image. The archived onboard colour reader reads a narrow sector at the bearing of the nominated slot, and the scenario releases the vote after its configured camera delay. Copies of the chassis pose, estimated pose, camera vote and scan age are available on the same time axis in Simulink. The desktop replay shows a continuous sequence of rendered views and the decisions from the native runs. The enlarged camera crop marks the nominated pillar position.

## Full-mission comparisons

In the matched outage we hide pillar colour between 4 and 14 seconds and keep LiDAR available. The original policy commits green for the first red pillar and parks after making 9 of 12 correct passes. The comparison policy waits when there are no red or green votes, commits red when visibility returns, makes all 12 passes correctly and parks. Geometric checks score the signed side of each rear-axle crossing, chassis clearance from every solid throughout the run, and the stopped outline inside the bay. They use the simulated trajectory independently of the controller's parked flag.

All 20 nominal courses passed these checks, covering 198 crossings in both directions. The closest modeled body-to-pillar gap was 47.3 mm. The generator varies layout, visibility range, image brightness, camera delay, gyro drift and LiDAR latency. The scenarios sample a course family with a fixed bay and a fixed witness slot on the first straight. [Scored results](results/sensor-scores.json) · [Seed and case generator](makeSensorCases.py)

We then froze 12 layouts with new seeds and no layout shared with the first set. The nominal sensor-and-control model parked in all 12 and made 135 of 135 correct-side crossings. This check kept the earlier fixture geometry and varied the other positions, colours and observation settings. The smallest modeled body-to-pillar gap was 47.0 mm. [Frozen cases](sensor-holdout.json) · [Per-layout scores](results/held-out-layouts.json) · [Native outputs](results/depth-and-holdout-native.zip)

We also run the clear-camera course without wall position updates. At 11.99 seconds the simulated chassis first contacts the red pillar on the right side. With wall updates it completes the same course. This comparison holds the random seed, odometry model and layout fixed.

In a separate check, we evaluated 73,518 valid bearings in 245 scans from physical run `30061` against the same wall geometry at the Optical Motion Tracking poses. The median scan median absolute range error was 27.8 mm and the median scan 90th percentile was 91.8 mm. The real scan is acquired across time and the registration uses one approximate pose per scan. A simple modeled scan cannot reproduce every field return. The physical comparison motivates additional bias and mounting-angle cases and sets the context for the smaller pose errors seen in the simulator. [Physical comparison by sweep](results/physical-lidar-geometry.json)

We tested the effect of combined scanner range and yaw offsets on the same course. With 10 mm and 0.65°, or 22 mm and 1.3°, it passed all twelve pillars on the required side and parked. At 38 mm and 2.2° it made six correct passes and contacted a parking wall at 65.32 seconds. These assigned offsets are a sensitivity test. The physical residuals include mounting, field geometry and clock registration among other effects.

In a recorded camera approach, the archived onboard reader identified both colours rendered into 25 matching physical exposures. The real slot detector picked up the inserted return in 12 corresponding range sweeps. The Matrix applies the two inputs together and varies timing, appearance and return quality independently. On the moving car, the revised colour reader supplied 12 observations for the planner to confirm green. Optical Motion Tracking recorded three left-side passes around the virtual pillar. The moving test used the car's existing approach policy. The matched Simulink missions tested the revised reader and approach policy together. [Recorded sensor augmentation](README.md#changing-a-recorded-camera-exposure) · [Moving-car readings and passes](SIGHTLINE.md#paired-colour-readings-on-the-moving-car)

## Reproduce

Open the parent `full-mission` directory in MATLAB R2026b with Simulink. Select an in-process Python 3.12 environment with NumPy and OpenCV. The replay exporter also uses Pillow. The vehicle fit in the linked recorded study uses Optimization Toolbox. The model runs independently of robot hardware.

```matlab
root = fullfile(pwd,"field-test");
params = readmatrix(fullfile(root,"results","parameters.csv"));
python = pyenv;
out = fullfile(tempdir,"carltron-sensor-mission");
runMissionLab(python.Executable,fullfile(out,"comparison"), ...
    fullfile(root,"sensor-comparison.json"),params,true);
runMissionLab(python.Executable,fullfile(out,"seeded"), ...
    fullfile(root,"sensor-courses.json"),params,true);
runMissionLab(python.Executable,fullfile(out,"holdout"), ...
    fullfile(root,"sensor-holdout.json"),params,true);
runMissionLab(python.Executable,fullfile(out,"ablation"), ...
    fullfile(root,"sensor-ablation.json"),params,true);
runMissionLab(python.Executable,fullfile(out,"alignment"), ...
    fullfile(root,"sensor-alignment.json"),params,true);
```

The `Sensor signals at steering` sink writes estimated position, heading, LiDAR age, scan sequence, pixel vote and accepted wall fits at each steering tick. The [native results archive](results/sensor-native-runs.zip) includes the 100 Hz vehicle trajectories and the scope results for the matched tests. From `field-test`, run `python scoreCourses.py PATH_TO_CASE_GROUP scores.json` for geometric scoring. To rebuild the interactive replay, run `python exportSensorReplay.py OUTPUT_FOLDER PATH_TO_CASE_GROUP [MORE_CASE_GROUPS]`. Copy `mission-replay.html`, `mission-viewer.js` and `field-corner.gif` alongside the exported files and open `mission-replay.html`. The continuous fisheye sequence is rendered from the saved vehicle states. Query labels are taken from what the controller actually received in the test.

The model starts from a known bay and uses planar range geometry, a calibrated camera projection and a kinematic chassis. The geometric scorer detects wall and pillar contacts by chassis overlap. The odometry-ablation and alignment cases stop at the first modelled contact. The moving-car audit measures a separate part of the transfer by checking exposure timing, the onboard colour decision and the car's passage around the virtual pillar.
