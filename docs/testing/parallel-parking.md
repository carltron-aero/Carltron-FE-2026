# 8. Parallel parking

[Engineering journal · Contents](../../README.md#journal-contents)

With a perpendicular reverse entry, the full length of the car has to fit across the 200 mm bay depth. For a parallel finish, it is the narrower width of the car that has to fit across that dimension. The bay still extends 200 mm out from the wall. Its length along the wall is 1.5 times the car’s measured parking length, including parts within 100 mm of the mat that can interact with the markers. Full parking points require the whole footprint to fit inside. If we measure from each wheel on the same side of the car to the wall, those two distances must agree within 20 mm. That made both position and heading part of our design target. [Bay dimensions](https://wro-association.org/wp-content/uploads/WRO-2026-Future-Engineers-Self-Driving-Cars-General-Rules.pdf#page=8) · [Parking criteria](https://wro-association.org/wp-content/uploads/WRO-2026-Future-Engineers-Self-Driving-Cars-General-Rules.pdf#page=41) · [WRO measurement clarification](https://wro-association.org/competition/questions-answers/)

We worked backwards from that finish. Starting at the desired axle position and heading, we traced the final reverse turn back out of the bay. The other end of that arc gives us the position and heading the car needs before starting the final turn. We call this the staging pose. To reach it from a stop in the driving lane, the car reverses through an entry turn and then along a short straight. Throughout both turns the nose and rear corners swing beyond the axle path, so we check the swept body outline too.

This geometry suggested how to divide the tests. An inaccurate final turn would put the staging target in the wrong place for every approach. A late stop in the lane could make a perfectly calibrated target unreachable on one approach. We measured the final turn first, then the effort needed to start each leg and the distance needed to stop it. Finally we drove the complete manoeuvre from different lanes.

## Parking sequence and handoffs

| Step | What lets the controller advance |
| --- | --- |
| Brake in the approach lane | The car confirms it has stopped. It checks the measured pose against the starting conditions for the reverse entry, and realigns if a safe correction is available. |
| Reverse entry arc | The first turn brings the car towards the staging line. When the car has settled, the controller uses the measured end pose to choose the connector to staging. |
| Reverse to the staging pose | If a short trim or reverse connector cannot reach a suitable pose, the controller can move forward to gain room and try again. |
| Reverse into the bay | The controller checks the starting position and heading, the clearance through the final arc, and the stopped footprint before it reports a park. |

![Time spent braking, entering, restaging and making the final reverse turn in the two physical rehearsals](../figures/parking-handoff-rehearsals.svg)

*The car took a short trim in `a1616`. In `8eb24` it moved forward and reversed to a new staging pose before executing the final arc. The shaded intervals come from the logged controller states on a common time axis, beginning at the lane stop. [Recorded stages and configuration](data/obstacle-physical-rehearsals-2026-11-24.json)*

## Calibrating the final reverse arc

The staging pose depends on how far the rear axle moves during the final turn. We first modelled the turn with a symmetric 109.9 mm radius. If the car turns differently to the left and right or settles away from the end of the ideal arc, that model will give the planner the wrong staging point. We measured separate radii and endpoint offsets, then tested whether they improved predictions on 28 later endpoints. All three forecasts had the same camera-derived starting pose and requested final heading.

| Physical trial set | Scored endpoints | Symmetric radius | Radius by steering setting | Radius and endpoint offsets |
| --- | ---: | ---: | ---: | ---: |
| v38 | 16 | 11.0 mm | 9.7 mm | **2.5 mm** |
| v39 | 12 | 10.2 mm | 9.3 mm | **2.5 mm** |

Each value is the median distance between the predicted rear-axle endpoint and the position measured by Optical Motion Tracking after the car stopped. One v39 attempt stopped when the tracking data was too old and was repeated. Adjusting for where the axle settled at the end of the turn accounted for most of the improvement. These manoeuvres used targets marked in software, and all three forecasts were scored using the same camera measurements. [Calibration parameters, model and all trial results](../../models/simulink/parking-arc/)

![One matched reverse steering comparison and predicted and observed changes in target error across all ten pairs](../figures/parking-reverse-arc.svg)

*Left, the ends of two geometric forecasts and the observed endpoints of a matched pair in v38. The dotted segment applies the calibrated endpoint offset. Right, measured and predicted changes in distance to target for all ten pairs. Positive values favour selecting the steering setting.*

We also asked whether choosing a different steering setting for each finish was worth the added decision. In ten matched pairs, selecting among five settings improved eight physical endpoints over fixed steering at magnitude 0.80. The model predicted a **3.61 mm** median reduction in target error. On the mat the median gain was **1.60 mm**, with two losses of 1.56 and 0.45 mm. The larger improvement in the preceding test had come from predicting where a fixed turn would settle. We kept the steering magnitude fixed. The parking planner uses the measured radius for each direction and applies the corresponding endpoint offset when placing the staging target. We checked the resulting body clearances with settled optical poses.

## Launching the parking legs

In the v64 test, each parking leg started from rest. The earlier controller began at low motor duty and raised it until the car moved. We had measured that starting from rest takes more effort than keeping the car rolling. We set a launch duty for each leg. Once the car moved, the controller switched to the duty measured for its target speed and added a limited correction using measured speed. On the reverse entry turn, it started at 15% duty and used 13.1% as the rolling value for 0.15 m/s. Both figures are for Drive/Brake mode, which alternates powered motion with braking. [Starting and holding motion](drivetrain.md#starting-duty-and-hold-duty)

We tested three cycles per controller on approach lanes 50 and 60 cm from the outer wall. Both controllers used the same forward approach and 0.60 m/s speed limit. We timed each parking leg from the first logged drive request to the first sample where OTOS showed at least 2 mm of axle movement. Starting at that sample, the speed in the direction of travel also had to exceed 0.02 m/s for three readings in a row. We required both checks because in an earlier test the sensor had reported speed while its position readings stayed fixed. [Floor sensor readings near rest](otos.md#checking-motion-near-rest)

![Requested duty and initial OTOS displacement for the first two reverse entry arcs on the 60 cm lane](../figures/parking-launch-v64.svg)

*v64 reverse entry, the first two cycles on the 60 cm lane. The left panel shows the requested duty. The marked points on the right meet the displacement and speed criteria.*

| Parking leg | Legacy ramp (s) | Calibrated duty (s) |
| --- | ---: | ---: |
| Reverse entry arc | 1.029–1.248 | 0.093–0.113 |
| Reverse staging | 1.033–1.405 | 0.073–0.097 |
| Final parking turn | 0.934–1.020 | 0.125–0.126 |

All six cycles reached the parked pose in the test bay. Five also returned to the start. The last calibrated-duty cycle stopped on the return when the tracking guard reported stale data. Its parking launches remain in the comparison. The selected launch samples preserve the individual measurements and source hashes. The shorter launches in these six cycles support calibrating breakaway and rolling duty separately. This comparison measures launch latency on the test lanes. The later v95 trials below assess parked-pose error and clearance.

## Recorded bay-test outcomes

**112 of 119 approach-to-park cycles finished with the car’s footprint inside the bay.** We drove these trials with the current motor across 30 campaigns as we refined the controller. Each attempt exercised the approach, the lane stop and the reverse manoeuvre on the mat. We scored the parked footprint using the onboard or optical record against the defined bay boundaries. Seven attempts ended before a scored finish. [Per-cycle outcomes and counting method](REPRODUCING.md#counting-parallel-parking-results)

The standalone cycle let us repeat the parking manoeuvre from different approaches. In a full mission the route planner has to deliver the car to that same stop after lap three. We checked that handoff in the full Obstacle runs. [Full Obstacle missions](international-integration.md#full-run-validation)

## Choosing the reverse staging speed

A higher reverse speed is useful only if the car can still settle at the staging pose. On the wide approach, the car can keep reversing as it straightens out of the entry turn. On a tighter approach, we stop after that turn and check the next leg from the position and heading where the car actually settles. To test whether extra speed saved time on the wide lane, we kept the last 60 mm of clockwise staging at a 0.12 m/s target in v90 and varied the speed leading into that zone.

Four trials used an 80 cm lane, the rolling handoff and a 0.15 m/s entry setting. Increasing the staging setting from **0.30 to 0.40 m/s** raised peak OTOS speed from 0.302 to 0.410 m/s. The recorded interval from the lane stop to the staging endpoint fell from **4.15 to 3.48 s**. With the **0.50 m/s** setting, the two peaks rose to 0.473 and 0.475 m/s, and the staging endpoints came at **3.45 and 3.71 s**. The higher setting added peak speed, with little or variable gain in the complete interval. We selected 0.40 m/s for the clockwise 80 cm approach. These four trials support the selection for that geometry. They give little information about the variation of each setting across repeated runs.

![Measured reverse staging speed against remaining distance and each trial's elapsed staging interval](../figures/parking-staging-v90.svg)

*Clockwise v90, four rolling trials. The left panel shows native OTOS feedback during staging. The right panel includes the entry turn in the interval from lane stop to the staging endpoint.*

The full campaign parked in all 12 cycles across the 40, 50, 60 and 80 cm lanes and completed all 11 scheduled returns. Camera 2 supplied usable settled poses for 11 of the 12 parks. In those 11, the median rear-axle error relative to target was **5.5 mm** and the smallest projected margin to the virtual mouth was **17.2 mm**. The remaining park is retained in the completion count and has no optical margin. [Source records and calculation](REPRODUCING.md#checking-clockwise-parking-and-staging)

## Parked poses in four approaches

In four counterclockwise v95 tests, we started the manoeuvre from four different lanes. The car drove on the mat, with the bay boundaries represented in software. Camera 2 supplied 13 or 14 frames per finish to estimate the rear axle's position and heading after the car stopped. We placed the car's top-view outline at that measured position and angle. To find the clearance at the bay's open side, we subtracted the distance of the farthest corner or edge from the wall from the bay depth of 200 mm.

| Approach lane from outer wall | Rear axle distance from target | Absolute heading error | Margin to virtual mouth |
| --- | ---: | ---: | ---: |
| 40 cm | 3.2 mm | 0.70° | 20.6 mm |
| 80 cm | 5.2 mm | 0.08° | 24.9 mm |
| 60 cm | 5.8 mm | 0.20° | 25.2 mm |
| 50 cm | 6.0 mm | 1.51° | 23.0 mm |

![Projected body outline and clearance to the virtual bay mouth after the v95 40 cm approach](../figures/parking-footprint-v95.svg)

*The 40 cm approach had the smallest estimated mouth margin. At the settled Camera 2 pose, the rear axle was 113.8 mm from the wall and the farthest point of the projected outline was 179.4 mm from it.*

All four manoeuvres finished within the virtual bay. The controller paused and made a slower retry on the 40 and 60 cm approaches after its estimated position shifted. The settled onboard rear axle estimate differed from Camera 2 by 11–14 mm. The table reports heading error against the target and body margin at the final pose. The outline is a top-view model scaled to the vehicle dimensions. The experiment assesses settled fit against virtual boundaries. Clearance to physical markers during the manoeuvre and final wheel-to-wall distances require separate measurements.

## Comparing onboard and optical margins

How much clearance should the planner believe it has at the end of a park? A few millimetres of axle translation move every corner of the body, while a heading error can move one end closer to a barrier than the other. For each finish with a Camera 2 observation, we drew the same chassis outline twice. We placed it first where the onboard estimate said the car had stopped, then where the field camera measured it. In both cases we measured from the closest part of the outline to each edge of the 345 × 200 mm virtual bay. We had paired poses for 11 clockwise and four counterclockwise parks. The unobserved clockwise finish remains in the completion count.

![Onboard and optical outlines for the largest clockwise mouth discrepancy, with signed margin differences on each bay edge](../figures/parking-clearance-disagreement.svg)

*Left, the v90 60 cm finish with the largest mouth discrepancy. Right, the 15 paired finishes on all four edges. Positive values mean the onboard pose gave a larger margin. The 10 mm line marks the allowance used in the earlier geometry screen.*

The clockwise example gave **32.8 mm** to the mouth from the onboard pose and **17.6 mm** from the optical pose. Applying only the onboard axle translation to the optical pose accounts for almost the full **15.2 mm** difference. Changing the heading then moves that margin by less than 0.1 mm. In the counterclockwise campaign, the largest overestimate was **13.4 mm at the right end**, mostly due to the along-bay axle offset. The mouth was still the closest boundary in both sets.

Subtracting the earlier 10 mm allowance from every onboard margin would still leave at least one edge overestimated in **8 of 15** measured finishes. Using the largest counterclockwise discrepancy as an allowance for the clockwise set would miss one finish by 1.8 mm. For each virtual bay we calculated settled margins for every edge with that session's controller and camera calibration. That comparison motivated checking both directions before setting a clearance allowance. [Recorded poses and calculation](REPRODUCING.md#checking-settled-clearance)

## A missed lane stop

In the v96 test from the 50 cm lane, the car missed its stopping position before the first reverse turn. We checked speed and position separately because either can move the brake point. At about 48 mm of estimated distance remaining, the requested speed was down to 0.150 m/s while OTOS still reported 0.231 m/s. The position estimate had also fallen behind the observed progress. Four successive wall fits called for corrections of 28–36 mm, which the approach limited to 6 mm each.

![Recorded v96 approach speed before the brake write and rear axle positions relative to the target](../figures/parking-lane-stop.svg)

*v96 counterclockwise approach. Left, target speed and logged OTOS feedback before the first brake write. Right, the onboard pose at the end of the stop and the settled Camera 2 pose in field coordinates relative to the target. The inferred brake X subtracts the OTOS-measured travel during braking from the settled optical position.*

The optical estimate put the settled axle about 29 mm past the target and 20 mm farther from the outer wall. OTOS measured about 9 mm of along-lane motion after the brake write. Combining those readings puts the brake point roughly 19 mm beyond the target. That reconstruction identifies a late brake command as well as the remaining travel once braking began.

Over 0.56 s of the approach, Camera 2 measured 369 mm of forward travel, LiDAR wall fits gave 359 mm and the floor sensor reported 326 mm. The position used for steering was typically just 6.2 ms old, yet it could still be behind the car. Of 47 accepted wall fits, 39 reached the 6 mm limit on how much each could correct the estimate. We replayed the recording to see how different limits help the estimate catch up and how much bad data they let through from a single incorrect wall fit. [Translation replay](parking-translation.md)

The car then drove the **entry** arc from that displaced launch. The onboard estimate at the end of the arc differed by about 4 mm and 0.3° from the prediction initialised at the recorded launch pose. It arrived much farther from the nominal staging path because its launch position had already shifted. The direct connector from the recorded arc endpoint required 3.05 m⁻¹ of curvature against a 3.00 m⁻¹ limit. The recovery path available in that build was also rejected, and the run stopped before the final parking turn. In a later geometry replay, a revised pull-forward gave the reverse staging connector more room to straighten and reduced the required curvature to 0.99 m⁻¹. That is a result from the saved pose and vehicle model. The physical test results above belong to the earlier driven versions.

That diagnosis changed what we modelled. We kept the calibrated final turn and used the recorded approach speeds to test whether anticipating the slowdown would bring the axle to the lane target under better control. [Lane controller and brake sensitivity](../../models/simulink/parking-control/)

[Continue in the journal · 9. MATLAB and Simulink](../../README.md#9-matlab-and-simulink)
