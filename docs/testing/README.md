# Testing and development

We check three different outcomes on the field. Complete runs establish whether the car can finish the challenge. Optical Motion Tracking measures the path of the rear axle independently of the onboard estimate. Replaying the same sensor observations then lets us change one part of an algorithm without changing the run it is being judged on.

The [full-run validation](german-final.md) covers three laps and parking. The [parking clearance study](parallel-parking.md#comparing-onboard-and-optical-margins) examines a different question. A controller can report a parked pose even when it overestimates the clearance at one edge of the body. Both studies define the finish or clearance they measure.

## Test setup

In the first tracking comparisons, the stationary measurements looked promising, but the moving trajectories differed much more. Part of the problem was timing. A camera image reaches the PC after it was exposed, and the robot records its measurements on a different clock. We therefore had to look at the measuring setup itself before using it to judge the robot's localisation.

As we extended the tests, we also started using tracking during the measurement sequence. The program can check the robot's endpoint and correct the return to its starting area. For the faster straight runs, tracking also measures how far the robot has travelled. This became important once we found that OTOS could underestimate the distance at speed.

| Topic | What we tested |
| --- | --- |
| [Test setup and recording](measurement-system.md) | Recording the sensors and cameras together, matching their timestamps and repeating tests. |
| [Motor and drivetrain tests](drivetrain.md) | Speed, starting behaviour and braking across both motor configurations, plus the measured fit and the applied duty limit in the competition build. |
| [OTOS testing](otos.md) | Read rate, missing movement, sensor replacement and mounting heights of 10, 14 and 20 mm. |
| [Camera localisation](camera-localisation.md) | Finding wall features and trying learned position estimates from the same images. |
| [Localisation and driving tests](localisation-development.md) | OTOS and LiDAR fusion, and a four-lap comparison of steering prediction using command, gyro and optical trajectory measurements. |
| [LiDAR motion compensation](lidar-motion.md) | Replaying the same 479 high-speed wall pairs with three projection methods and comparing the resulting scan geometry. |
| [LiDAR response at a stationary wall](lidar-wall-response.md) | Checking the apparent wall shape in native returns and testing whether a learned correction transfers to held-out field areas. |
| [Open-layout matching study](open-layout-matching.md) | Comparing three wall-map policies on the same 4,608 simulated moving scans. |
| [Recorded obstacle decision](obstacle-decision.md) | Matching one pillar across camera queries, slot updates and the route and steering logs. |
| [Camera and LiDAR timing](sign-timing.md) | Reconstructing scan availability for 38 recorded confirmations and comparing a conditional recheck in Simulink. |
| [Experimental depth sensing](../driving-strategy.md#measuring-the-height-of-a-sign) | Comparing depth candidates, measuring mounted USB delivery and testing an independent range observation in Simulink. |
| [Control timing on the Pi](control-timing.md) | Comparing command intervals under two recorders and matching motor writes to control ticks on a driven parking approach. |
| [Parallel parking tests](parallel-parking.md) | Calibrating the reverse arc, measuring launch delay and parked poses, and tracing a missed staging handoff to the lane stop. |
| [LiDAR translation during parking](parking-translation.md) | Comparing the response to accumulated odometry error and individual biased LiDAR fits on two saved parking runs. |
| [International runtime integration](international-integration.md) | Testing start classification, estimator recovery with saved inputs and the body envelope along the planned Open loop. |
| [Open and Obstacle field qualification](current-field-results.md) | Checking all 64 Open placements, two matched surprise-sign runs and the change in motor duty across an Open block. |
| [Same-build Obstacle campaign](b53/) | Repeating the eight-layout physical start block and checking each build, finish and occupied-gate decision. |
| [Combined competition field campaign](combined-field-release.md) | Checking the startup, discovery and parking results across the latest Obstacle layouts. |
| [Full-brake model](../../models/simulink/braking/) | Fitting a sustained brake response, testing it on separate campaigns and checking travel against Optical Motion Tracking. |

## What changed on the car

A slow OTOS read loop and a loss of optical motion both make the car’s position estimate lag, but they respond to different interventions. Disabling encoder acquisition brought the OTOS reader back to about 150 Hz. The sensor still missed travel in the straight runs. Changing the window height on the replacement sensor improved those measurements, and we kept the 20 mm mount for subsequent controller tests.

The independent cameras also let us distinguish path following from localisation error. In the lap tests the rear axle could stay close to the commanded route while the OTOS-only position drifted away from its optical reference. Adding LiDAR wall observations reduced that disagreement in the recorded runs. The timing sensitivity and the protective stops are reported with the individual tests.

The [measurement data and analysis guide](REPRODUCING.md) shows how to recalculate selected journal results offline and regenerate the archived figures. It also lists the runs behind the archived figures. The large original recordings stay outside Git.
