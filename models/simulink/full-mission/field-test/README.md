# A virtual pillar on a recorded drive

[Full-field sensor simulation and native reproduction](SENSOR-MISSION.md)

Our car uses LiDAR to locate a possible pillar and the onboard fisheye camera to read its colour. The clearest way to test what that colour changes is to hold the approach fixed and change the pillar. We can do this on a saved drive, where the chassis follows exactly the same path in both experiments. In Simulink we let the controller steer, so its choice changes where it takes the next image.

![The physical car approaching a marked field location and three crops from the same onboard frame](virtual-field.png)

[Open the field and mission replay](index.html) after downloading this folder. The first view synchronizes the overhead recording and onboard crops. The vehicle view overlays two forecasts on the moving car, including the interval where both missed the bend. The two mission views follow the simulated vehicle, show the image query and allow a jump to first sight.

### Changing a recorded camera exposure

We used 25 consecutive native exposures from field run `30061`. For each one, we placed a 50 × 50 × 100 mm virtual pillar at the same point on the mat. We interpolated the rear axle and heading between Optical Motion Tracking samples bracketing the exposure on the saved clock mapping. The camera calibration projects the pillar surfaces into the 1100 × 1100 RGB image. The gold cross identifies the virtual position in the overhead view. The PC–Pi clock bracket for this run had a 5.9 ms half-width. Exposure alignment is approximate.

An experimental observer searches nine columns at a nominated range and bearing. On the original image it found no qualified colour in 25/25 frames. With the red and green inserts it returned the matching colour in 25/25 frames each. The three searches used identical recorded poses, backgrounds and exposure settings. These are repeated observations of one approach. The result measures response to the injected pixels. A matching recording with a physical pillar is still needed to measure registration and real-to-rendered agreement.

We then put the same exposures through the archived onboard colour reader. It selects a narrow arc of the image from the LiDAR bearing and samples the native YUV pixels. It reproduced all 75 labels. On the two modified streams we retained the original sensor planes outside the inserted silhouette and its chroma samples. The supplied [image check](checkRecordedInjection.py) repeats both classifiers from the saved pixels.

LiDAR also matters on the physical car. A camera overlay alone cannot create the range cluster that normally requests a colour reading. We projected the same virtual footprint into copies of 12 recorded scans in the interval, retaining nearer measured returns. Between 25 and 90 of the 2160 bins per scan received a virtual return. This replay uses one registered pose per scan. The camera and range adapters run offline. The full-mission bench below uses synthetic range clusters and a simulated pose during the drive. Live delivery, timing and robot response to a virtual obstacle on the mat remain unmeasured.

The competition slot detector found the target position on **0/12 original scans and 12/12 augmented scans**. The scorer supplied all valid returns in each version and looked up the target slot after detection. [Recorded ranges and detector outputs](results/scan-observations.json) · [Reproduction](checkRecordedScans.py)

### Giving the controller the wheel

The 10 ms Simulink loop gives the archived command authorizer, navigation and parking code the simulated vehicle state. In the paired colour experiment, the initial course, vehicle model, range returns, camera lag and simulated start all stay fixed. We render the sign at its relative bearing and range. The colour observer receives the pixels and a search location. The renderer alone receives the surface colour.

The first rear-axle crossing was 189 mm left of a visible green pillar and 192 mm right of a visible red pillar at the same coordinates. Both missions made three correct passes. When we covered the red pillar, all 178 colour queries returned empty. The planner committed green at 11.20 s through its timeout fallback and took the wrong side on all three laps. The same fallback happened to choose correctly for a covered green pillar. Recording the side of each crossing exposed a failure a finish-time comparison could easily miss. [Per-case scores and camera query counts](results/camera-score.json)

We reproduced the failure in Simulink using the archived onboard colour reader. In a matched comparison we restored the same red image at 14.00 s. The original policy had already committed green at 11.20 s and made zero correct passes. Our comparison policy suppresses the default green decision when neither colour has a vote. It confirmed red at 14.65 s, made three correct passes and parked at 60.65 s. With red visible from the start both policies committed at 7.80 s and made three correct passes. With the pillar covered for the full 110 s test, the candidate never committed a colour or crossed the pillar and was at rest at the end. Permanent loss still leaves the mission incomplete. The change runs in the model harness.

### Driving a seeded course

The campaign samples 20 layouts in both directions. Each has a fixed witness position on the first side and additional randomly placed, independently coloured pillars on two further sides. Some sides carry a pair separated by one metre. First-sight distance, camera delay and brightness also vary. The starting bay stays clear. The seed generator describes this subset of possible courses. [Seed generator](makeCourseCases.py) · [Exact scenarios](course-cases.json)

The renderer includes the 3 m outer boundary, 1 m central island, neutral ground and walls, and the visible pillars composited far to near. It models simple surfaces and idealized range returns. Every new view follows from simulated motion. The motion estimator receives a simulated pose. Tyre slip, real lighting, LiDAR reconstruction and the Pi scheduler each need their own field evidence.

We score all three crossings of **each** pillar, the minimum body separation from every pillar, the inner and outer field walls and the two parking walls, and the final outline and speed in the bay. The recorded test harness also contains an assertion that the single-sign late-discovery fixture must request a retreat. Earlier sightings on a random field can be passed without a retreat. The table records that fixture verdict separately from the course geometry. [Scores for every seed and pillar](results/course-scores.json) · [Independent trajectory scorer](scoreCourses.py)

All 20 seeds completed three laps and parked, with **198/198 correct-side crossings** of 66 pillar placements. The smallest modeled body-to-pillar gap was **47.6 mm**. Those results describe the seeded field family and its controlled lighting. The covered-red control shows what happens when we deliberately take away an assumption that holds in all twenty.

### Testing the simulated vehicle against a physical bend

Two recorded missions supplied the fit. Eight later missions supplied the evaluation, including a low-battery run. In each window both vehicles start at the observed rear axle and receive the same sequence of logged speed and steering commands. At the next optical endpoint, the scorer finds the largest discrepancy between corresponding points on the chassis outline.

![Physical corner replay with the original and field-fitted vehicle outlines](field-corner.gif)

Over 144 one-second navigation windows, the median of the eight run medians fell from 146 to 56 mm. All eight improved. Half-second navigation windows improved from 39 to 29 mm across runs. During parking, the one-second result grew from 52 to 122 mm, worse in all eight. We therefore use the fitted response for forward navigation and retain the existing model for parking, reverse and departure. These are local forecasts on this field. A clearance in the simulated course alone cannot establish the same clearance on the mat. [Parameters](results/parameters.csv) · [Forecast endpoints](results/forecasts.csv) · [Independent results and clock sensitivity](results/field-score.json)

### Reproduce the experiments

Use MATLAB R2026b with Simulink and Optimization Toolbox for the fit. The mission and image studies use Python 3.12, NumPy and OpenCV. Start in the parent `full-mission` folder and select a Python environment with these packages available.

```matlab
addpath(pwd,fullfile(pwd,"field-test"))
work = fullfile(tempdir,"carltron-field-reproduction");
runFieldVehicleStudy(work)
p = readmatrix(fullfile(work,"parameters.csv"));
env = pyenv;
runMissionLab(env.Executable,fullfile(work,"pixels"),fullfile(pwd,"field-test","camera-cases.json"),p);
runMissionLab(env.Executable,fullfile(work,"paired-red"),fullfile(pwd,"field-test","paired-controls.json"),p);
runMissionLab(env.Executable,fullfile(work,"courses"),fullfile(pwd,"field-test","course-cases.json"),p);
runMissionLab(env.Executable,fullfile(work,"ring"),fullfile(pwd,"field-test","ring-controls.json"),p);
runMissionLab(env.Executable,fullfile(work,"recovery"),fullfile(pwd,"field-test","evidence-controls.json"),p);
runMissionLab(env.Executable,fullfile(work,"paired-outage"),fullfile(pwd,"field-test","timed-ab.json"),p);
```

From `field-test`, run `python checkRecordedInjection.py` to reclassify the supplied native crops and sensor sample pixels. `python checkRecordedScans.py` repeats the competition slot detections. `python checkFieldStudy.py results` independently recomputes the forecast errors. `python scoreCourses.py PATH_TO_COURSE_OUTPUT scores.json` scores the 20 native trajectories written to the MATLAB `courses` directory. The [camera geometry and range composition](camera/virtual_field.py) accept local arrays. The source-frame identifiers, hashes and recorded clock offsets are included in the [recorded-frame index](replay-media/injection.js).

The [native traces](results/native-traces.zip) contain the full 100 Hz trajectories and mission reports. Extract them to inspect the exports without running MATLAB. The [Simulink vehicle and controller](results/carltron_field_mission.slx) and [vehicle comparison model](results/carltron_field_vehicle.slx) open with the parent folder and this folder on the MATLAB path. For a continuous camera video, run `python renderDrive.py PATH_TO_COURSE_OUTPUT/course-26112300 camera.mp4 --fps 15` against a native MATLAB output directory containing that case's report and trajectory.
