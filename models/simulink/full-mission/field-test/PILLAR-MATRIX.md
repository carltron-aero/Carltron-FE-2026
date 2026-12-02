# The Matrix

The Matrix injects simulated observations into the car's live camera and LiDAR data in real time. For a virtual pillar at a known position on the mat, we calculate where it would appear in the camera image and what ranges LiDAR would measure as the car moves. We control when each sensor sees the pillar, then trace a change in colour, range or timing through the detector and planner to the route the car takes.

## Changing the view of an existing pillar

The existing-pillar mode starts from a LiDAR cluster already detected in the registered slot. It keeps the measured ranges and colours only the camera samples that fall within the projected pillar. The recolouring alters chroma while retaining luminance, so the visible surface remains the same shape and keeps its brightness variations. To delay the colour observation, the same samples become neutral until the car reaches the selected approach line. The detector can still report the existing object throughout the approach. The delayed-colour mode does not try to erase a physical obstacle from the collision checks.

In a desktop test of the unpacked Pi build, the same red input frame classified as red in the reference and green with recolouring, with identical LiDAR points and detector hits. With the camera reveal line 0.62 m ahead of the pillar, a sample taken at 0.77 m returned OTHER and one taken at 0.52 m returned RED. The test supplied rendered frames and range arrays in memory. Its field counterpart still requires verifying registration against the physical pillar.

The Simulink comparison holds the pillar's underlying geometry and red colour fixed and varies the camera input between red, green and delayed red. All three cases first saw an obstacle at 6.5 s and all parked. With a red camera view the car took the required side all three times. With a green camera view it took the opposite side all three times. With red withheld until 7.9 s, the decision moved from 7.2 to 8.6 s and all three target passes remained correct. The geometric scorer measures the crossing side against the underlying scene. [Native results](results/existing-pillar-scores.json) · [First-passage trajectories](results/existing-pillar-crossings.svg)

```matlab
environment = pyenv;
runPillarMatrix(environment.Executable, fullfile(tempdir,"carltron-existing-pillar"), "existing")
```

## Position-triggered visibility

A fixed delay tests what happens when an observation arrives at a particular time. To test the distance available to react, we set separate camera and LiDAR reveal lines before the first pillar. Each line is evaluated at the sensor's sampling step from the simulated rear-axle pose. After the first approach passes the line, subsequent laps retain visibility. The model logs the actual release position and time, the first usable colour query, the planner's colour commitment and the first physical-scene crossing.

Six matched Simulink missions use the same course, controller, starting pose, fixed sensor delivery delays and 0.70 m/s speed request. The nominal lines and outcomes were:

| LiDAR reveal before pillar | Camera reveal before pillar | Outcome |
| ---: | ---: | --- |
| 540 mm | 540 mm | 12/12 correct, parked, 101 mm minimum clearance at the target |
| 420 mm | 420 mm | 12/12 correct, parked, 101 mm minimum clearance at the target |
| 300 mm | 300 mm | 12/12 correct, parked, 74 mm minimum clearance at the target |
| 220 mm | 220 mm | Red confirmed, target never crossed |
| 540 mm | 300 mm | Stopped 304 mm before the pillar, camera line never reached |
| 540 mm | 220 mm | Stopped 304 mm before the pillar, camera line never reached |

The 300 mm case therefore depends on which sensor gives the planner its first observation. With the earlier LiDAR detection the car stops to confirm colour before the camera is allowed to see it. The sampled lines bracket behaviour for this simulated course and controller. They do not establish a physical stopping distance. [Measured releases and native scores](results/approach-reveal-scores.json)

```matlab
environment = pyenv;
runPillarMatrix(environment.Executable, fullfile(tempdir,"carltron-approach-reveal"), "approach")
```

## Case definition

MATLAB writes the complete case definition before testing. The study crosses two intended colours, four camera appearances, three LiDAR profiles and three schedules. The camera appearances are a reference tint, a dark matte tint, a bright stripe representing glare and a shifted RGB tint. The LiDAR profiles use all eligible returns or cap the inserted returns at eight or three per sweep. The capped profiles add seeded range noise. The three-return profile also adds an 8 mm bias. These are assigned stress inputs. The images approximate appearance and the returns approximate a scanner response. Neither is a measured reflectance model.

The three schedules are normal appearance, late camera only and late appearance in both sensors. On the recorded approach the late gate opens at 7.220 s on each affected sensor's own acquisition clock. The native missions use 7.90 s from the simulated start, chosen to be later than the reference case's first commitment. The Pi recipes use approach lines 0.95 m and 0.62 m before the pillar. Each setup evaluates the same experimental factors in its own time or distance reference.

## Test stages

| Stage | What varies | What we score |
| --- | --- | --- |
| Recorded approach | 72 combinations and two controls on the same 12 sweeps and camera tape | The packaged competition build's slot hits, eligible camera votes, confirmation time and selected passing side. This replay opens a fixed confirmation window. An undecided case means the replay did not collect enough evidence in that window. |
| Simulink | Selected combinations on a four-pillar course. The virtual car starts in the bay, drives the course and attempts to park with sensor observations generated from its changing pose. | The first decision and actual side at each crossing, minimum pillar clearance from the chassis and final placement in the bay. |
| Pi experiment | One virtual pillar on the otherwise unchanged physical field. Virtual returns enter a separate detector input and the camera reader receives edited samples at the corresponding exposure. | Detector and colour events, the live planner's decision and the passage measured with Optical Motion Tracking. |

The front end preserves nearer physical returns and leaves a beam's original value in place when a virtual return is withheld. In the pillar-only missions the wall fit uses the unaltered background scan. On the Pi the obstacle detector receives its own scan copy. Localisation, wall/collision checks and the motion watchdog use the existing physical inputs. The pillar renderer changes the pixels inside the projected silhouette while retaining the surrounding recording or image. A separate illumination setting can scale the surrounding pixels as well. The RGB values describe rendered pixels and can be set independently of the scenario's expected passing side.

The field implementation changes one pillar at a time. It can also record a disturbed copy of the LiDAR ranges, alongside samples of the original ranges. The copy currently provides a field diagnostic. It does not replace the physical wall or motion reference used by the Pi's active estimator.

The first moving Pi attempt selected Free Race, which kept its detector off. Its logs and trajectory serve as the empty-field baseline. The separate obstacle-mode candidate keeps the physical start pose and direction estimate and waits for a fresh detector-ready sweep before releasing departure. The stationary and moving Pi tests play different roles. In the stationary checks the software can observe the simulated sign with physical drive inhibited. In a moving test the camera exposures, the scan and the command must agree on the result, and independent trajectory measurements establish the passing side. See the [main mission evidence](SENSOR-MISSION.md).

## Moving car with a virtual pillar

We left the physical lane clear and placed a virtual 50 mm pillar at field X = 600 mm, Y = 1,980 mm. The isolated Raspberry Pi build supplied the obstacle detector with ray intersections and edited the camera samples it normally reads for that target. The planner received the same type of measurements it would use on the real field. Optical Motion Tracking measured the rear-axle path independently. The approach speed cap was 0.38 m/s.

| Moving run | First recognised colour | Rear-axle offsets at the pillar line, laps 1–3 | Finish |
| --- | --- | --- | --- |
| Green, original injection | Green | −198, −98, −94 mm | Parked |
| Red, original injection | Red | −16, −95, −97 mm | Parked |
| Red, revised injection | Red | +190, +188, +188 mm | Parked |
| Red, revised injection with a 62 cm camera reveal | Red | +179, +188, +189 mm | Parked |

Positive offsets are to the right in the direction of travel. The scoring line requires at least 30 mm on the expected side. The values describe the rear axle relative to a virtual object. Physical chassis clearance to a real pillar would require a separate measurement. [Run recipes, measurement counts and scores](results/moving-transfer.json)

The first red run moved toward the inside lane, then returned toward the centre. The detector had suspended observations during the sharp turn. When it resumed at a heading about 38° away from the nominal straight, the injection still hid the pillar behind its 30° heading limit. The empty sweeps caused the planner to clear the slot before the car passed it. We replayed the recorded scans and replaced that heading limit with ray intersections throughout the approach corridor. This recovered nine red target detections on the sampled sweeps while producing identical localisation and physical collision inputs. The corrected run used ten injected red camera observations for its first commitment, followed the right-side route on all three laps and parked.

![Optical Motion Tracking compares the moving green run and both red runs at the virtual pillar line.](results/moving-transfer.png)

The next run changed the camera reveal line from 95 cm to 62 cm and retained the 95 cm LiDAR onset, the virtual pillar geometry and the driving settings. The first usable red exposure moved from **0.49 to 0.88 s** after the first LiDAR target hit. The planner's commitment moved from **1.54 to 1.70 s** after that hit. At those instants the measured rear axle was about **0.63 and 0.56 m** from the crossing line, respectively. The later case passed on the correct side on all three laps and parked. Its first crossing offset was 10 mm smaller, which is comparable to the held-out fixed-marker residuals for this camera registration. The result supports the same passing-side decision at the later reveal on this course.

![Measured LiDAR hit, usable red exposure, planner commitment and first crossing for the two red reveal settings.](results/moving-transfer-timing.png)

The [measured optical samples and camera-vote records](results/moving-transfer/) use the first LiDAR hit in each run as time zero. The optical clock uses camera host-receipt times aligned to the Pi through the four shortest recorded clock exchanges. The audit accepts a crossing only when two northbound optical samples bracket the line within 0.35 s. It also checks that every camera measurement named by the first commitment was available before that decision. The fixture can therefore report a failed passage even when the robot confirmed a colour and parked. [MATLAB field audit](../../matrix-project/matrixAuditMovingTransfer.m)

~~~matlab
addpath("models/simulink/matrix-project")
matrixAuditMovingTransfer(fullfile(tempdir,"carltron-moving-transfer"))
~~~

For a separate numerical check from the repository root, run `python -B models/simulink/full-mission/field-test/verify_moving_transfer.py`. It interpolates each crossing from the saved optical positions, checks the availability times of the camera votes and prints the archived Simulink reveal results.

## Reproduce the desktop experiments

Open `models/simulink/full-mission/field-test` in MATLAB R2026b. Use an available Python 3.12 executable with NumPy and OpenCV, as in the [mission lab setup](SENSOR-MISSION.md#reproduce). The recorded replay reads the included `30061` camera and scan fixtures and calls the packaged production perception and planner code. The closed-loop stage uses the native model runner and its archived competition controller bridge.

```matlab
environment = pyenv;
runPillarMatrix(environment.Executable, fullfile(tempdir,"carltron-pillar-matrix"), "all")
```

The `"replay"` and `"mission"` stages can also run separately. MATLAB writes the JSON recipes, the per-case replay scores and the outcome chart. Simulink writes the 100 Hz vehicle and sensor traces. The geometric scorer uses the saved trajectories and chassis outline. `field-profiles.json` contains the same appearance and range profiles in the distance-gated format for the Pi experiment.

## Results

The [recorded matrix](results/pillar-matrix-recorded.svg) contains eight correct decisions, 40 undecided cases and 24 cases without a slot hit. The two controls are outside those counts. The original tape produced no hit. The aged camera control still produced 12 slot hits but the frame-age check rejected all colour votes. The [per-case results](results/pillar-matrix-recorded.csv) retain the controls, counts and decision times.

| First red pillar in Simulink | First colour commitment | Minimum gap at the target pillar | Correct crossings across the whole course | Parked |
| --- | ---: | ---: | ---: | --- |
| Both sensors visible normally | 7.20 s | 106.34 mm | 12/12 | Yes |
| Camera late | 8.60 s | 106.27 mm | 12/12 | Yes |
| Camera and LiDAR late | No target commitment | 11.69 mm | 4/12 | No |

The last case entered the first along-track crossing around 8.22 s. Its first target camera query was at 27.35 s, on the next approach. The geometry scorer credited four passages before the mission ended. It did not detect a chassis contact. [Scores for all seven native mission cases](results/pillar-matrix-missions.json)

## Scene disturbance study

This study changes the scene and the measurement process separately. We use a 43% camera-signal gain for the shadow case, move the pillar 35 mm inward and 45 mm along the course in the placement case, and reduce the standard 50 × 50 × 100 mm pillar to 28 × 34 × 55 mm in the size case. For intermittent returns we retain the virtual pillar response on two of every six LiDAR sweeps. The combined case varies the camera signal, geometry, sweep visibility and scan together. The lighting model applies a gain to the simulated image. On the Pi, the equivalent experiment scales the YUV samples read around the virtual target.

For the wall case we move the reported right-wall returns inward by 35 mm. We associate each beam with the original wall first, preserve its residual, and use the ray angle to compute the revised range. Closer returns outside the wall-association gate are retained. In the scan distortion case we add a sinusoidal range error with a 22 mm amplitude in the scanner's bearing frame. The Simulink estimator still fits the nominal map. The geometry scorer uses the unshifted wall and the actual simulated pillar footprint. On the Pi, the test build samples these alterations on a parallel copy of the real scan and records original and altered ranges. The active estimator and collision checks continue to use the original scan. [Geometry and range implementation](camera/lidar_disturbance.py) · [Pillar profiles](camera/pillar_profile.py)

The replay found the smaller pillar on 12 of 12 sweeps, but the colour reader returned OTHER for all 12 associated exposures. For the intermittent pillar, it found the slot on 4 of 12 sweeps, and those four exposures returned red. Neither replay reached a route decision inside the recorded window. The reference, shadow, and moved-pillar cases reached the correct decision.

Run the extended comparison with the same MATLAB and Python setup.

```matlab
environment = pyenv;
runPillarMatrix(environment.Executable, fullfile(tempdir,"carltron-scene-disturbances"), "disturbances")
```

The batch exports the scene recipes, replay events, native trajectories, sensor traces and a comparison of the reported pose with the simulated chassis pose. The right-straight pose comparison uses moving samples at the same Simulink tick, with the estimated pose and the simulated pose kept as separate signals.

| Scene | Correct crossings | Parked | Minimum gap at the target pillar | Right-straight position error, 95th percentile |
| --- | ---: | --- | ---: | ---: |
| Reference | 12/12 | Yes | 106 mm | 0.9 mm |
| Ambient shadow | 12/12 | Yes | 106 mm | 0.9 mm |
| Moved pillar | 12/12 | Yes | 142 mm | 0.9 mm |
| Smaller pillar | 0/12 | No | 169 mm before the run ended | 0.7 mm before the run ended |
| Intermittent returns | 12/12 | Yes | 11 mm | 0.9 mm |
| Right-wall shift | 12/12 | Yes | 83 mm | 24 mm |
| Range distortion | 12/12 | No | 104 mm | 10 mm |
| Combined scene | 12/12 | No | 116 mm | 26 mm |

The intermittent mission parked but failed the fixture's separate check for a confirmed red decision. The minimum gap is measured over the trajectory covered, so a run that never passes the target can report a relatively large gap. The simulator detected no chassis contact in these cases. These are matched simulated pose errors, with the 0.9 mm reference reflecting the simulated conditions. [Complete scene scores and recipes](results/matrix-scene-disturbances.json)
