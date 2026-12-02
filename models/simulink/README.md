# 9. MATLAB and Simulink

[Engineering journal · Contents](../../README.md#journal-contents)

## The Matrix

In the Obstacle Challenge, our car must complete three laps, pass red pillars on the right and green pillars on the left, then parallel park. A traffic pillar can be in exactly the right place and still look different on competition day. A shadow might delay the first clear view of its colour, or a second object in the same part of the image might supply the wrong colour. We wanted to reproduce those situations at a chosen point in a drive and measure how the car responded.

What if our car could drive on the real mat while seeing a slightly different field? We call our setup **the Matrix**, after the movie. As the car drives, we inject simulated observations into its live camera and LiDAR data in real time. The obstacle detector uses a modified copy of the LiDAR scan, while localisation and collision checks use the original scan. The onboard software still has to find the pillar, read its colour and choose a passing side.

For a virtual pillar, we set its position and size on the mat. As the car moves, we calculate where the pillar's outline would appear in the camera image and what ranges LiDAR would measure. We inject those pixel values and ranges into the corresponding places in the live readings. We can change the colour or brightness of an existing pillar, reduce the returns from a virtual pillar, or let each sensor see it at a different distance. In one test, we set the LiDAR and camera reveal lines at 95 cm and 62 cm before the pillar, measured from the rear axle. [Sensor profiles and vehicle test setup](full-mission/field-test/PILLAR-MATRIX.md)

We use MATLAB to define the cases and check the recorded decisions and trajectories. In Simulink we can repeat a whole mission with the archived planner and a proposed change on the same course. Simulink advances the car after each command, so a decision to brake changes the next scan and camera view. We use the physical car for selected tests where we need its actual sensor pipeline and motion. [Model and sensor signals](full-mission/field-test/SENSOR-MISSION.md)

We used two tests to decide how to handle a colour reading that may belong to another pillar. The first varied both the colour reader and the approach in a closed-loop model. The second exercised the revised colour reader on the moving car, with the existing approach.

| Test | Result |
| --- | --- |
| Matched Simulink missions | The combined policy met **6 of 6** required pass or hold outcomes, compared with **1 of 6** for the original controller. On the clockwise course, correct passes rose from **9 of 12 to 12 of 12**. The drive took 5.17 s longer. Clearance at the affected pillar rose from 87 to 101 mm, while the smallest gap across all pillars fell from 76 to 44 mm. [Rerun the comparison](REPRODUCE.md#rerun-the-headline-pair-in-simulink) |
| Moving car with injected observations | The revised reader rejected **33 false red readings**, kept **38 green readings** and supplied the **12 observations** the planner used for confirmation. The optical record confirmed three left-side passages around the virtual green pillar. [Recorded readings and passes](full-mission/field-test/SIGHTLINE.md#paired-colour-readings-on-the-moving-car) |

The native trajectories let us check when the car committed to a passing side, how close it came to the signs and whether it held without passing when colour stayed unavailable. We regenerated all six matched missions with both policies from a clean download in MATLAB R2026b. The six visibility cases also reproduced four holds and two passes followed by parking. The same command audited the five saved moving-car drives against their optical and camera records. [Editable MATLAB project](Carltron-Matrix-MATLAB-Project.zip) · [One-command verification](REPRODUCE.md#regenerate-the-result-in-matlab) · [Regenerated scores](native-award-checks.json)

### Model checks against field measurements

The moving Matrix test checked the colour reader with the car's existing approach controller. For localisation and parking, we could also compare a modelled design choice directly with motion observed on the field.

| Design decision | Field evidence |
| --- | --- |
| Use the beam midpoint as the time of a LiDAR fit. | Against the camera reference on four recorded missions, propagating from the beam midpoint reduced median position disagreement from **20–23 mm to 7.5–11 mm**. The production estimator retained the native beam clock. [Matched steering observations](localization-timing/) |
| Start the parking launch ramp below the measured breakaway duty. | Two matched starts reached 5 mm of travel in **161 and 168 ms**, down from 632 and 531 ms. Logs from 12 later starts show the preload reached the first PWM update. [Parking launch and PWM records](parking-launch/) |
| Use different turning radii and signed endpoint offsets for the reverse parking turn. | Against optical measurements of nine later turns, median endpoint prediction error fell from **17.66 to 7.46 mm**. The calibrated forecast was closer in eight turns. [Reverse-turn model and recorded missions](parking-arc/mission-transfer/) |

We regenerated the localisation and reverse-turn comparisons in MATLAB R2026b. Both reproduced the archived summaries, including the optical clock shifts used to test sensitivity. [Native field-model run record](native-field-transfer.json) · [Run both comparisons](REPRODUCE.md#rerun-the-models-against-field-motion)

### A colour reading from the wrong pillar

Our car uses LiDAR to locate a pillar and looks for its colour in the corresponding sector of the fisheye image. We wanted to know what would happen if LiDAR saw a near green pillar before the camera could see its face, while a farther red object was already visible in the same sector. That combination is difficult to stage repeatedly at the same point on a physical approach. In the Matrix we could keep the target, the background object and the reveal conditions fixed as we compared the two versions of the software.

On a matched three-lap Simulink course, the original reader picked up red from the farther object before the near green face became visible. The planner used that reading and passed the green pillar on the wrong side on each lap. It parked after **9 of 12 correct passes**. To identify the source of the false readings, we removed background objects from reconstructed camera views one at a time. A single background pillar was enough to reproduce the false colour in all 21 selected exposures. [Matched mission traces](full-mission/field-test/SIGHTLINE.md) · [Reconstructed exposures](full-mission/field-test/SIGHTLINE.md#isolating-the-cause)

![Three simulated camera views of the same target with its green face hidden or visible and the red background pillar present or removed](full-mission/field-test/results/sightline-counterexample.png)

We changed the reader to accept a colour only if it appears where the lower face of the LiDAR target should be in the camera image. When the face was still hidden, we let the simulated car approach slowly if it had enough distance to stop. Checking the face alone rejected the unrelated colour and left the car stopped before the face became visible in all three delayed courses. With the slow approach alone, the car parked on all three courses, and every target decision used colour without the required evidence. With both changes, it confirmed the colour and passed correctly on all three courses. Across six cases fixed in advance, the original policy met one required outcome and the revised policy met all six, including two in which it was meant to hold because the colour was unavailable. [Case definitions](full-mission/field-test/results/sightline-frozen-fixtures.json) · [Component comparison and acceptance checks](full-mission/field-test/SIGHTLINE.md#isolating-the-cause)

On the matched clockwise course, the revised policy confirmed green, made **12 of 12 correct passes** and parked. It took about five seconds longer, and its smallest gap to any pillar on the course fell from 76 to 44 mm. Scoring the passing side, the evidence available at the decision and the clearance separately let us verify the correction for this case and see what it cost. [Decision and trajectory scores](full-mission/field-test/results/sightline-requirements-ledger.csv) · [MATLAB verification code](matrix-project/matrixAuditMission.m)

### Checking the correction on the moving car

We then ran the revised colour reader on the moving car, using its existing approach policy. The Pi projected measured LiDAR returns into the camera image at the time of exposure and used the same lower-face check as in Simulink. We injected the near pillar into LiDAR and the farther red object into the live camera data. We delayed the near pillar's green face in the camera. Both readers processed the same modified exposures. Before the green face appeared, the original reader returned red on **33 exposures**. The revised reader rejected all 33 and retained all **38 green readings** once the face was visible.

The onboard planner used 12 of those green readings for its first confirmation. Optical Motion Tracking measured the rear axle about **200 mm to the left of the virtual pillar on each of three laps**, and the car parked. MATLAB can reconstruct the decision from the timestamped observations and the passes from the optical positions. This drive checked the colour reader in the isolated Pi build. We measured the effect of the new approach behaviour and its clearance trade-off in the matched Simulink test above. [Onboard source and recipe](full-mission/field-test/onboard/README.md) · [Recorded exposures and passes](full-mission/field-test/SIGHTLINE.md#paired-colour-readings-on-the-moving-car) · [Verify the drive in MATLAB](REPRODUCE.md#verify-the-moving-car-result)

During the physical Obstacle campaign, one short sign could also appear in two nearby image regions. Candidate 55 resolved that field case using the distribution of colour and the depth returns at the two possible sign positions. The route selected the required lane and the car confirmed a park on both repeats with the physical bay dividers in place. The field record traces the position choice and lane lock in the competition application. [Candidate 55 field comparison](../../docs/testing/combined-field-release.md#resolving-one-short-sign-assigned-to-two-positions)

![Original and revised colour readings on the same onboard exposures, with the three measured passes beside the virtual pillar](full-mission/field-test/results/live-sightline-decision.png)

### Changing when a pillar becomes visible

To check whether changing colour alone could change the route, we kept the red pillar and all LiDAR settings fixed in Simulink. In the second run we changed only the pixels representing that pillar in the camera input, from red to green. The two runs first detected the pillar at 6.5 s and both parked. The car passed it on the right with the red view and on the left with the green view on all three laps. A separate desktop check exercised the same recolouring and timed reveal in the packaged Pi reader. [Fixed-pillar test and replay](full-mission/field-test/PILLAR-MATRIX.md#changing-the-view-of-an-existing-pillar) · [Compare the two simulated camera views](full-mission/field-test/matrix-replay/index.html)

![Simulated paths around the same red pillar when the camera receives red and green views](full-mission/field-test/results/existing-pillar-crossings.svg)

We also tested how far ahead the car needs to see a pillar. In one Simulink test, we set both sensors to reveal the pillar when the rear axle came within 300 mm of its centre line. The car passed correctly on all three laps and parked, with 74 mm minimum body clearance at the target. At 220 mm it eventually confirmed red and stopped short of passing. Giving LiDAR an earlier view in the 300 mm camera case made the car brake a few millimetres before the camera reveal line. The car had a range to the pillar and held there waiting for colour. [Reveal lines and first crossings](full-mission/field-test/PILLAR-MATRIX.md#position-triggered-visibility)

For the revised approach policy, we held the clockwise course and LiDAR settings fixed and varied the camera reveal line and delivery delay. At **320 mm** the car confirmed green, passed correctly on all three laps and parked with both **90 ms and 180 ms** of added delivery delay. At 240 and 280 mm, it held before the reveal line in all four tests, without committing to a colour or passing. At the closest point, the chassis was 146 mm from the pillar. This gives us a measured transition for the tested course and settings. [Six-case visibility comparison](full-mission/field-test/SIGHTLINE.md#reveal-distance-and-delivery-delay)

On the physical mat we first had to verify the test setup itself. One attempt started in Open Challenge mode on the empty mat, so the isolated build now waits for a fresh LiDAR sweep processed by the obstacle detector before departure. In a later red-pillar drive, the test software stopped generating the pillar's returns when the car turned. The logs showed why the planner could first confirm red, then lose the pillar and pass on the wrong side. Extending the generated returns through the lane change restored nine target detections when we replayed the original sweeps. The car then passed the virtual pillar on the right on all three laps in a repeat drive. [Startup and moving test records](full-mission/field-test/PILLAR-MATRIX.md#moving-car-with-a-virtual-pillar)

With that setup checked, we moved the red camera reveal line from **95 to 62 cm** and kept the LiDAR reveal fixed. The first usable red exposure was captured **0.39 s later** relative to the first LiDAR hit. The planner still confirmed red with the rear axle about 0.56 m before the pillar line and the car passed correctly on each lap before parking. The recorded timestamps let us check the time of the first usable exposure, the images used by the planner and the passage on the same drive. [Normal and delayed red runs](full-mission/field-test/PILLAR-MATRIX.md#moving-car-with-a-virtual-pillar)

![First LiDAR detection, usable camera exposure, colour confirmation and first crossing in the two moving red runs](full-mission/field-test/results/moving-transfer-timing.png)

The same optical scoring method gives **0 of 3** correct passes for the original red injection and **3 of 3** for each of the two revised runs. All three runs parked. Checking the side of the measured crossing exposes the failure that the finish alone would miss. The desktop audit reconstructs those crossings from the saved positions and checks which camera votes were available at commitment. [Reproduce the audit](../../REPRODUCE.md#check-the-published-results-on-a-desktop)

### Camera timing on the car

Seeing the pillar and delivering a colour result to the planner are two separate events. We replayed the first window in which the planner collects colour readings, using archived camera results. The replay matched the outcome in **35 of 35 later-day holds** with a recorded decision. In 13 cases, the remaining readings in that window were already too few to give either colour a majority. The recorded counts showed this a median **3.43 s** before the planner's response, which identifies an opportunity to flag the hold earlier. [Recorded sign holds and Simulink monitor](sign-holds/)

We used the earlier recordings to estimate how long it took for a completed camera result to reach the planner's control update. Adding that lag reduced the median error in predicting when the update began from **62.3 to 17.6 ms** on 1,046 later votes from 31 runs. That gives us a measured basis for choosing which delays to test in Simulink. [Timing comparison](sign-holds/reproduced/timing-comparison.csv)

### Other conditions we tested with the Matrix

We varied what each sensor reported during 74 replays of the same recorded approach, including two controls. We changed the pillar's size, shade or glare, limited its LiDAR returns per sweep, or switched those returns on and off across sweeps. With all eligible returns, both colours produced the correct route choice across four appearances. In one test, the detector still found the pillar with up to eight returns per sweep and the replay ended before a colour decision. With up to three returns per sweep, it missed the pillar. In separate tests, it detected a smaller pillar in all 12 sweeps without reading its colour and an intermittent pillar in four of 12 sweeps. [Appearance and return-count experiments](full-mission/field-test/PILLAR-MATRIX.md#results)

We also tested errors that affect localisation. In Simulink we altered LiDAR ranges to make a wall appear in a different position, or added a range error that varied with scan angle. We then measured how the estimated pose and the path changed. On the Pi we recorded the altered ranges alongside the original scans, which still fed localisation and collision checks. The appearance and range settings define repeatable test conditions. Matching them to particular physical surfaces would require separate measurements. [LiDAR disturbance model](full-mission/field-test/camera/lidar_disturbance.py) · [Scene variants and measured effects](full-mission/field-test/PILLAR-MATRIX.md#scene-disturbance-study)

| Changed observation | Effect in the matched Simulink mission |
| --- | --- |
| Later camera view | The first colour decision moves from 7.2 to 8.6 s. The car passes correctly 12 times and parks. |
| Later camera view and LiDAR detection | The car passes the first pillar before confirming its colour. Clearance there drops from 106 to 12 mm and the car fails to park. |
| Intermittent returns at the first pillar | The car makes 12 correct-side passes and parks, but never confirms the target's colour. Clearance there drops from 106 to 11 mm. |
| Right wall reported 35 mm farther inward | On that straight, median sideways position error shifts 23 mm outward relative to the simulated chassis. The car still parks. |
| Range error varies with scan angle | The car makes 12 correct-side passes and fails to park. |

[Camera and LiDAR delay results](full-mission/field-test/results/pillar-matrix-missions.json) · [Scene disturbance results](full-mission/field-test/results/matrix-scene-disturbances.json) · [MATLAB runner](full-mission/field-test/runPillarMatrix.m)

The Matrix lets us repeat the same observations after a software change and compare decision time, passing side, clearance and recovery. The moving-car test above checks which colour readings reach the actual planner. The closed-loop simulations let us compare approach policies on the same course and under the same reveal conditions.

## Vehicle model and physical validation

For comparisons like these to help us choose a controller, the simulated car has to respond reasonably to the commands we give it. We aligned commands with Optical Motion Tracking in MATLAB and fitted the forward response with Optimization Toolbox using two recorded drives. Then we tested the fit on one-second windows from eight later drives. We began both models at the same measured rear-axle pose and applied the same recorded commands. At the end of each window, we measured the largest gap between corresponding points on the predicted and measured chassis outlines. That metric captures both position error and the effect of heading error at the corners of the car.

We evaluated 144 one-second navigation windows. We took the median outline error for each drive, then compared the median across the eight drives. It fell from **146 to 56 mm**, with improvement on all eight. For parking windows, the same comparison went from **52 to 122 mm**, so we kept the previous model for departure and parking. We also checked the virtual walls against 245 physical LiDAR sweeps. The median absolute range difference, summarised first per sweep and then across sweeps, was 28 mm. That includes effects from scan timing, registration and simplified field geometry. [Model fit and held-out evaluation](full-mission/field-test/README.md#testing-the-simulated-vehicle-against-a-physical-bend) · [Forecast overlay on the physical car](full-mission/field-test/field-corner.gif) · [Recorded and simulated LiDAR ranges](full-mission/field-test/results/physical-lidar-geometry.json)

## Closed-loop mission simulation

To follow the decisions through a full mission, we connect the vehicle and sensor models to the archived onboard software. Simulink advances the chassis every 10 ms. The next motion increments, LiDAR rays and fisheye image depend on where the car moved. The estimator starts from the known bay pose, fits walls at the scan acquisition time and carries the pose forward to the steering update. The original colour reader examines the rendered camera image where LiDAR has found a pillar. A MATLAB S-Function passes the observations to the archived Python planner, parking logic and motion authorisation. The planner uses the estimated pose and speed. The simulated chassis pose is available to generate sensor observations and score the trajectory. [Vehicle, sensor and controller model](full-mission/field-test/SENSOR-MISSION.md#vehicle-sensors-and-controller) · [Controller bridge](full-mission/mission_bridge.py)

The trajectory scorer checks which side of each pillar the rear axle passed, how close the chassis came and whether the stopped car fits inside the bay. All 20 development courses ended parked, with **198 of 198 correct-side crossings**. We then froze the model and tested 12 further layouts. All 12 parked and all 135 crossings were correct. The smallest simulated body-to-pillar gap in that set was 47 mm. Both sets use a fixed bay and a designated pillar slot on the first straight. Direction, the other pillar placements, colours and sensor conditions vary within that course family. [Scoring code](full-mission/field-test/scoreCourses.py) · [Held-out layouts](full-mission/field-test/sensor-holdout.json) · [Held-out scores](full-mission/field-test/results/held-out-layouts.json)

![Simulated car position, fisheye image and LiDAR scan at the same point in a mission](full-mission/field-test/sensor-mission.png)

The same course let us isolate what happens when the controller loses a source of evidence. We obscured the camera image from 4 to 14 s on a four-pillar mission while leaving LiDAR available. The original timeout rule assumed green for the first red pillar and finished with 9 of 12 correct passes. Changing only the timeout behaviour to wait for a valid colour gave the planner a red confirmation at 14.57 s. It passed correctly 12 times and parked. In a separate run with the camera clear, disabling LiDAR wall corrections let the pose drift until the car contacted the first red pillar. [Matched camera and localisation tests](full-mission/field-test/SENSOR-MISSION.md#full-mission-comparisons)

We also tested whether the car could resume a mission after a temporary loss of permission to move. In a separate Simulink case, we withheld command authorisations for 160 ms. The archived motion process requested braking 50 ms after the first omitted authorisation. When the stream returned, the car resumed, passed the pillar correctly on all three laps and parked. [Authorisation-gap test and trajectory](full-mission/README.md#results)

Finally, we used two recorded LiDAR processing schedules to deliver simulated scans to the wall fitter. The 95th-percentile age of its latest accepted fit was 110 ms with a fixed delay, 510 ms with the recorded encoder-on schedule and 193 ms with the encoder-off schedule. These figures use the simulated wall fitter. A separate set of tests using the WRO card draw extended coverage beyond the fixed-bay course family. On one draw the planner confirmed green at 3.65 s, but the chassis contacted the pillar at 7.39 s while leaving the bay. We kept that layout as a repeatable departure-clearance case. [Recorded scan schedules and card-draw tests](full-mission/field-test/TIMING-AND-LAYOUTS.md)

## Depth sensing and braking reserve

If a pillar comes into view late, stopping before contact may still leave too little room to back up and change sides. We used Simulink to test a lower speed limit while the colour was unknown. The speed calculation reserved distance for observation and command delays as well as braking. In one late-sighting case, it increased the chassis gap at the side decision from **36.0 to 73.7 mm**. The car had room to retreat, passed correctly on three laps and parked. With the shortest tested sighting distance, it held position and left the mission incomplete. [Braking reserve and failure cases](full-mission/envelope/)

On the physical car, Optical Motion Tracking measured median travel from the brake decision to rest of **159 mm at 1.01 m/s** and **202 mm at 1.24 m/s** in the two straight-line full-brake groups. There were two stops per group. These measurements give the scale of the braking term. In the Simulink study the speed cap also reserves travel before braking and applies a separate allowance for the body and sign geometry. [Physical braking tests](../../docs/testing/drivetrain.md#braking-tests)

We then asked whether the SEN0581 depth sensor could provide a range before LiDAR did. We verified 3,238 frames from six recordings and used the observed USB arrival intervals in Simulink. The depth model casts a 100 × 100 range image and applies the sensor's distance quantisation. Two consecutive fresh frames need to agree on a small cluster above the floor before the estimate can affect speed. The fisheye camera still determines colour.

With LiDAR deliberately delayed in Simulink, a qualified depth estimate arrived at 6.75 s. The speed cap first applied at 7.20 s, **100 ms earlier** than with LiDAR alone. Both simulated cars passed all 12 pillars correctly and parked, with about 101 mm minimum clearance at the first pillar. Making all the depth pixels invalid reproduced the LiDAR-only trajectory exactly. The mounted sensor also delivered frames continuously during the stationary USB check. [Depth model, recorded data and comparisons](full-mission/field-test/DEPTH-RESERVE.md) · [Stationary sensor check](../../README.md#measuring-the-height-of-a-sign)

![Recorded and modelled depth returns alongside the two simulated speed requests for the same approach](full-mission/field-test/depth-reserve.png)

## LiDAR timestamps and the steering pose

A LiDAR sweep takes time to collect. By the time a wall fit is available, the car has already moved. Our estimator uses OTOS, the floor odometry sensor, to advance the fitted pose to the moment the car steers. Giving a fit a timestamp 34 ms too late omits about 24 mm of motion at 0.70 m/s. That made the midpoint of beam acquisition a better point to test as the start of propagation.

We replayed four physical missions in Simulink. Both timestamp conventions used the same accepted wall fits, fit delivery times and OTOS measurements. We could reconstruct both at 12,039 of 12,196 steering updates and scored them against the same qualified Optical Motion Tracking frames. The four per-run median position disagreements went from **20.4–23.3 mm to 7.5–11.0 mm** using the midpoint. All four still improved when we shifted the optical timing by 10 ms in either direction. A separate test in the production estimator on the Pi supported retaining the beam midpoint for later field builds. [Paired timing replay and Pi comparison](localization-timing/)

![Position disagreement against Optical Motion Tracking for the original timestamp and beam midpoint, including sensitivity to clock alignment](localization-timing/localization-comparison.png)

The new timestamp fixes one source of pose error. In one run, the published pose still disagreed with Optical Motion Tracking after an OTOS warning, even though the available wall fits remained close to the optical reference. That interval showed why we also need to check the odometry used between wall fits. [Odometry warning interval](localization-timing/)

## LiDAR correction age under load

A scan can arrive on time and still wait too long to become a usable position correction. For steering, we measure the age of the latest accepted fit from the beam midpoint. The lap controller asks to coast at 200 ms and to brake at 300 ms. A separate watchdog checks the age of the safety data and expires at 60 ms.

To find where the delay occurred, we made two passes on the same fixed test course with recording and extra image and depth processing active. We disabled encoder acquisition and encoder velocity processing for the second drive. OTOS supplied speed and steering feedback in both. Scans still arrived about every 67 ms, but the 95th-percentile wait from arrival to submission for fitting fell from **85 to 13 ms**. At steering, the 95th-percentile age of the accepted fit fell from **228 to 143 ms**. Recorded lap coast requests fell from 389 to zero. Both drives parked and each recorded a watchdog expiry at a different stage. This sequential comparison points to a delay after scan receipt under the tested workload. We kept encoder acquisition off in that configuration. [Run settings and timing breakdown](mission-timing/)

Simulink reproduced the recorded coast requests on the lap updates that had correction-age data. Making each correction appear 34 ms younger reduced the number of updates above the coast threshold from 389 to 134 in the encoder-on replay. In a separate comparison we added 100 ms to correction age while keeping the watchdog input fixed. These comparisons isolate the effect of correction age on the commands issued along a recorded drive. A different command on the car can change the next pose and sensor observations. [Threshold replay and model](mission-timing/)

## Parking launch, stopping and reverse geometry

Parking requires us to get the car moving promptly and then control it at low speed. In MATLAB we estimated that the approach ramp needed about 13.5% motor duty before the car moved. Starting the ramp at about 10.3% kept the starting command below that estimate while spending less time at duty levels that produced no motion. In two matched physical comparisons the time to the first 5 mm of travel fell from **632 to 161 ms** and from **531 to 168 ms**. In a later 12-cycle test we verified that the preload reached the motor on the first PWM update. [Launch fit, measured motion and applied PWM](parking-launch/)

Once the car is moving, the lane controller must follow a falling speed limit into the stop. In Simulink we replayed the same recorded speed limits through the archived Python controller and a version that starts slowing down based on the fitted motor response. Across three assumptions about the response at zero duty, the 95th-percentile speed error near the end fell from **0.089 m/s to 0.013–0.021 m/s**. The estimate of physical braking distance remained sensitive to the timing of the optical positions. [Lane-control comparison and braking measurements](parking-control/)

The field comparison used the model-based controller for forward Drive/Brake. Both drives on the fixed west-bay test course completed three laps and parked on the first final turn. At a request of 0.90 m/s, onboard median speeds were 0.645 and 0.639 m/s. The controller reached its 40% duty ceiling on about 99% of samples at that request. The field test shows where the controller reached the configured limit. The reduction in speed error above comes from the matched Simulink comparison. [Controller choice and applied duty](../../docs/testing/drivetrain.md#competition-speed-feedforward) · [Field run settings](../../src/competition/field-results.json)

For the reverse turn, we wanted a better estimate of where the chassis would end up. We compared the earlier symmetric arc with a forecast that uses separate effective radii and signed endpoint offsets. Both started from the same onboard pose before reversing. Across nine later turns with qualified optical tracking, the median endpoint disagreement fell from **17.66 to 7.46 mm**, with improvement in eight of the nine turns. [Reverse-arc model and field validation](parking-arc/mission-transfer/)

## Reproducing the work

The MATLAB Project includes the editable Simulink model, the saved input cases and the recorded measurements used for verification. It keeps the vehicle response, stopping reserve and connection to the competition controller visible in the block diagram. The runner records the command the planner authorises, the command applied to the car, and the observations available when it steers. The saved examples can also be read in a browser, and the local layout editor can send a newly drawn course to Simulink. [Download the MATLAB Project](Carltron-Matrix-MATLAB-Project.zip) · [Open the Simulink model](full-mission/field-test/results/carltron_sensor_mission.slx) · [Run a layout from the browser](full-mission/field-test/LOCAL-LAYOUT.md)

| What to reproduce | Evidence | Procedure |
| --- | --- | --- |
| Compare the two passing policies on the same simulated course | [Frozen cases](full-mission/field-test/results/sightline-frozen-fixtures.json) · [Decision and trajectory scores](full-mission/field-test/results/sightline-requirements-ledger.csv) | [Run the paired mission](REPRODUCE.md#run-the-paired-simulink-mission) |
| Check which colour readings the moving car used and where it passed | [Recorded Pi build, reader source and test recipe](full-mission/field-test/onboard/README.md) · [Timestamped observations and axle positions](full-mission/field-test/results/moving-transfer/) | [Verify the moving drive in MATLAB](REPRODUCE.md#verify-the-moving-car-result) |
| Recheck the physical LiDAR timing and parking launch decisions | [LiDAR timing comparison](localization-timing/) · [Measured launch response](parking-launch/launch/) | [Replay the recorded studies](REPRODUCE.md#reproduce-the-other-recorded-studies) |

### MathWorks product feedback

While replaying parking commands at a fixed step size, we found that a command transition close to a solver tick could reach the controller one step later than intended. In an early comparison, that changed the predicted clearance by up to 3.6 mm. We moved the transitions between solver ticks and checked which sample the controller received at every step. A **From Workspace** diagnostic that showed the selected sample and its time offset from the solver tick would have made the discrepancy easier to find. [Command timing and sample checks](parking-control/runtime-comparison/src/runProductionLaneComparison.m)

Team Carltron developed the competition software, designed the modelling approach and ran the testing campaigns. We used coding agents to help build the Simulink models, develop verification tools and prepare reports.

[Continue in the journal · 10. International course integration](../../README.md#10-international-course-integration)
