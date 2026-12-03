# 7. Localisation at driving speed

[Engineering journal · Contents](../../README.md#journal-contents)

When the car runs wide, we first check whether the steering controller has an accurate position estimate. We compare three lines through the same turn. The planner supplies the intended rear-axle path, Optical Motion Tracking measures the axle’s path on the mat, and the onboard estimate shows the position the controller uses. The difference between the camera and onboard positions measures disagreement about location. The distance from the camera position to the planned path measures how closely the car follows the curve. [Optical reference](../tracking/README.md)

We started with the measurement closest to the mat. A distance-scale adjustment can correct a consistent bias, but it cannot restore travel the floor sensor sometimes fails to register. Once we had checked the mounting height and the timing of the wall corrections, we could vary steering prediction and look for its effect in both the commands and the independent trajectory.

## Choosing the floor-sensor height

Missing motion can mean that the Pi is reading the floor sensor too slowly or that the sensor itself is undercounting travel over the mat. We checked the read rate first. In four straight legs at 80% duty, turning off reads from the motor encoder brought the floor sensor from 93–99 readings per second back to about 150. Transfers over the sensor's I²C connection were still short with the encoder on. The delay was in how long the Python reader took to run again. With the read rate restored, we could compare what the sensor measured at different heights.

To isolate the effect of sensor height, we need to change the window-to-mat distance while keeping the sensor position along the chassis and its orientation fixed. Interchangeable mounts on the removable front fixture let us do that on the same car. [How the fixtures attach](../mobility.md#replaceable-nose-and-test-fixture-mounts)

![OTOS board on a removable height-test fixture ahead of the steering axle](../figures/front-otos-height-fixture.jpg)

*The removable fixture used for the floor-sensor height trials.*

We kept the replacement module and its orientation fixed, and tested the window at 10, 14 and 20 mm above the same mat. At each height we compared stationary endpoints for 18 legs covering the same duty settings. The median absolute along-track difference between floor odometry and Optical Motion Tracking fell from 85 mm at 10 mm height to 53 mm at 14 mm and 9 mm at 20 mm. The corresponding 95th percentiles were 581, 244 and 20 mm, even though the reader stayed near 150 Hz throughout. We kept the 20 mm mount for the following trials. [Mounting measurements and exclusions](otos.md#mounting-height)

![Distance captured in powered travel and the independent endpoint check for all three OTOS mounting heights](images/mounting-heights.png)

### How much travel does the sensor retain in a turn?

A height that works on a straight can still give too little measured travel when the car moves quickly and changes heading at the same time. We drove a clockwise circle of 1.10 m radius for 26 measurement laps at each of two heights. The floor sensor used the same calibration throughout. We compared the distance reported by OTOS and by the field camera in separate 200 ms windows and grouped the windows by measured speed. We counted a severe under-read when OTOS reported less than 80% of the camera distance with the camera timestamps shifted by −20, 0 and +20 ms.

| Optical speed | 20 mm window height | 27 mm window height |
| --- | ---: | ---: |
| 0.95–1.35 m/s | 98.4% median travel retained | 101.6% |
| 1.55–1.75 m/s | 0 severe windows out of 75 | 30 out of 77 |
| 1.95–2.15 m/s | 89.1% median travel retained | 24.1% |

Three interrupted attempts at 27 mm ended before completing a measurement lap. The windows describe the completed blocks and share the conditions of their laps. In a shorter comparison covering the same two blocks at 18 and 20 mm, the middle speed band gave 9/80 severe windows at 18 mm and 0/74 at 20 mm. The 18 mm trials used another pack and a new camera registration. We use **20 mm** on this surface. At the 2.0 m/s request, LiDAR and gyro fallback carried the estimate for 76.8% of the two laps. [Window data and calculation](field-2225a/#mounting-height)

![Optical travel retained by the floor sensor at three mounting heights, grouped by measured vehicle speed](../figures/otos-height-speed.png)

## Sensor fusion

The floor sensor reports small movements frequently. Adding them gives us the latest position, with any earlier distance errors still carried in the total. The LiDAR gives us a reference against fixed walls, but by the time the wall fit is ready, the car has moved since the scan. Replacing the current position with the wall-based position would erase that intervening travel from the estimate. We correct the saved pose at the sweep midpoint, then add back the motion measured since.

The floor sensor reports both its position and its velocity. We compared the change between consecutive position readings with the distance implied by its reported velocity over the same time. Near rest, the position stayed fixed while the velocity reading still indicated motion. This disagreement is useful for detecting bad data. We handle heading changes separately so we can still use the gyroscope when the measured distance is unreliable. [Floor sensor measurements near rest](otos.md#checking-motion-near-rest)

For the supervised circle tests, the estimator combines the floor sensor’s position increments and gyro readings with motion-compensated LiDAR wall matches. The curve estimate comes entirely from those two sensors. We recorded acceleration separately for analysis.

Optical Motion Tracking supplies the stationary starting pose and supervises the drive. After the start, the navigation estimate evolves from the onboard inputs. We use the moving camera observations to score that estimate afterwards. Comparisons therefore share the optically measured starting pose and the safety limits of the supervised test.

## OTOS calibration

Checking the sensor's distance scale requires a reference at both ends of a leg. The speed calibration suite captures LiDAR bursts after the car stops at each endpoint. We built a browser viewer for the diagnostic scan archive. It lets us align the endpoint returns to the field walls, compare the raw OTOS and fused trajectories, and save the alignment separately. The analysis script averages each set of aligned endpoint poses and compares their separation with the recorded OTOS travel. This makes the reference independent of the OTOS distance accumulated during the leg. It also keeps the manually chosen alignment visible for review and lets us revisit it without rerunning the drive. [Endpoint capture and analysis workflow](../operations/calibration-and-test-suites.md#drivebase-speed-calibration)

We also looked at whether a better OTOS calibration could reduce the remaining error. We tried a constant distance scale, a small angle correction and an adjustment to the sensor's offset from the axle. We compared the fits across development recordings to check whether an adjustment carried over between runs.

The recordings were concentrated around one speed and turning direction. We retained the existing scale, angle and offset and continued to correct the integrated position increments against LiDAR walls.

## Lap tests

After measuring the floor sensor in isolation, we wanted to see how localisation and steering behaved together as speed increased. We requested one lap at each speed from 1.0 to 1.3 m/s and used the field cameras to compare the axle with both the onboard estimate and the planned route.

![Requested and observed speed, and localisation disagreement over four completed laps](images/curve-pilot.png)

The robot completed all four laps. On the final lap, Optical Motion Tracking measured a steady median of about 1.23 m/s, with the controller at its 75% PWM limit for approximately 97% of the settled interval.

Across the run, we compared the rear-axle positions from the combined OTOS and LiDAR estimate with the positions measured by Optical Motion Tracking. With the original clock alignment, the median separation on the mat was 13.4 mm, and 95% of the comparisons were within 35.8 mm. On the last lap, the median was 232 mm for OTOS alone and 25 mm for the combined estimate. Both estimates use the same recorded motion and the same camera reference. [Effect of clock alignment](measurement-system.md#clock-synchronisation)

The camera trajectory also let us ask how closely the *physical car* followed its route on that final lap. Across 171 optical frames, the median distance from the observed axle to the planned path was **16 mm**, and 95% of observations were within **32 mm**. This is the path-following result at 1.23 m/s steady median speed. The 25 mm above compares two estimates of where the axle was at the same instant. [Per-lap measurements](../../tools/experiments/data/curve-pilots.json)

| Rear axle on the final lap | What we compared in the field plane | Result |
| --- | --- | --- |
| Localisation disagreement | Onboard pose and optical pose at matched times | 25 mm median with LiDAR and OTOS |
| Path following | Optical pose and nearest point on the planned route | 16 mm median and 32 mm at the 95th percentile |

In a later supervised run, the robot completed the 1.1, 1.2 and 1.3 m/s laps. It stopped in the first corner of the 1.4 m/s stage because the stopping envelope crossed its safety margin. [Stopping envelope](#stopping-checks)

## OTOS tracking errors

An earlier 1.4 m/s test stopped when OTOS reported a jump of about 22 mm backwards while its velocity reading still indicated forward movement. Over 200 ms, the distance from the position readings differed by about 60 mm from the distance implied by the velocity readings. The sensor's status byte was still `0x00`, so it had flagged no fault. We needed the controller to recognise the disagreement and recover from a short loss of reliable distance measurements.

In that test controller we added checks comparing position increments, reported velocity and the fused motion estimate already available at that time. If the translation becomes inconsistent, it temporarily ignores it while continuing to use the gyro and recent LiDAR observations. It allows this for up to 400 ms and requires 120 ms of clean increments before using translation normally again. If LiDAR support is missing or the interruption lasts too long, the test still stops. This optical-translation timer belongs to the circle-test controller. The later [field build's LiDAR age limits](../../src/competition/README.md#checking-the-field-build-off-the-robot) independently govern coasting and braking.

When we replayed the recorded incident, the new checks ignored the suspect translation for about 145 ms and then recovered. The checks issued no alerts on two comparison recordings. The recovery replay used the original braked trajectory and produced the same output up to each tick when we withheld later samples.

## Stopping checks

The later run stopped because of a prediction about where the car could travel during braking. The program estimates the car's path if it keeps turning and if it slides straight ahead. With 20 ms added to allow for older control data, the straight-slide estimate brought the car’s centre within about 230 mm of the wall, inside the 240 mm limit. The estimate with continued steering left about 472 mm of clearance, and the field cameras showed the car close to the intended centreline.

We then prepared a change to let these supervised tests continue when recent LiDAR, optical tracking, path alignment and measured yaw all support the turn. In that case, the straight-slide prediction is logged as a warning. The prediction with steering and the checks on actual boundaries, data age and faults remain active. We exercised that check on recorded states and with the car stationary.

## Speed and steering control

One fault crossed a boundary we had drawn in the software. Navigation could continue through a short loss of reliable floor translation, yet the earlier speed controller still watched the raw OTOS velocity and could stop on the same incident. We therefore gave the experimental speed controller the fused velocity available at that instant and retained raw OTOS in the log so we could see when the two diverged.

We first investigated the small side-to-side steering corrections on straights in replay. A longer lookahead where the next corner allowed it, together with a short steering filter, reduced changes between consecutive commands at the same recorded positions. The next field experiment used cameras to measure the car's response to a change in pose prediction. The test plan held the acceleration target at 1 m/s² while varying the speed target.

## Steering prediction on straights

Pure Pursuit chooses a point ahead on the route and computes a turn to reach it from the car's pose. Increasing the lookahead moves the target farther along the route. Predicting the pose instead moves the position and heading from which we calculate the turn. In v67 we advanced the estimated rear-axle pose along an arc using the current speed and measured yaw rate, then calculated the steering correction from that predicted pose. During a straight, a short yaw disturbance can rotate the predicted pose and change the correction even when the route ahead is straight. A longer prediction gives the disturbance more influence. We tested whether shortening that prediction made the car turn less from side to side.

We drove one clockwise session on the 3 m field with 0.50 m-radius corners, OTOS and LiDAR fusion, and the Pololu 4841 drivetrain. After a slow approach lap, we ran at 1.5 m/s requested with 100 ms and then 40 ms of prediction. At 1.6 m/s we reversed the order. The four laps shared the route, lookahead schedule, separate curvature feedforward and 85% duty limit.

On the same three straights at each speed, we measured how abruptly the controller changed its normalised steering command and how much the car's yaw rate varied. We used the root mean square of successive command changes and of the gyro yaw rate after removing a linear trend from each section. To assess path following separately, we measured the distance from the optically tracked rear axle to the planned route over each whole lap.

![Recorded rear-axle paths and matched straight steering and gyro traces for 40 and 100 ms prediction](../figures/pursuit-feedback-lead.svg)

*Laps 3 and 4 at the 1.6 m/s request. Every dot or cross on the left is an optical observation. The right panels show the same straight on each lap, aligned to the start of its measurement window.*

| Requested speed | Prediction | Optical speed, steady median | Steering step RMS | Detrended yaw RMS | Whole-lap cross-track P95 |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1.5 m/s | 100 ms | 1.53 m/s | 0.0168 | 38.7°/s | 75.8 mm |
| 1.5 m/s | 40 ms | 1.55 m/s | 0.0100 | 21.3°/s | 40.0 mm |
| 1.6 m/s | 40 ms | 1.61 m/s | 0.0108 | 29.4°/s | 47.5 mm |
| 1.6 m/s | 100 ms | 1.63 m/s | 0.0176 | 40.7°/s | 47.6 mm |

The 40 ms prediction reduced both straight-line metrics in all six matched sections. At the 1.6 m/s request, the median steering-step RMS fell by 38% and the median yaw residual RMS fell by 28%. The corresponding whole-lap cross-track P95 was 47.5 mm at 40 ms and 47.6 mm at 100 ms. The lower yaw variation supported using 40 ms for the next experimental controller tests. The 1.5 m/s pair also differed in cross-track deviation after acceleration. [Samples and calculation](REPRODUCING.md#checking-steering-prediction)

[Continue in the journal · 8. Parallel parking](../../README.md#8-parallel-parking)
