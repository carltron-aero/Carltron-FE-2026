# 10. International course integration

[Engineering journal · Contents](../../README.md#journal-contents)

A successful parking test starts from a known approach. In a complete run the car has to create that approach for itself. Its bay departure determines how it joins the first lane, and its speed and position after the last lap determine which reverse paths remain possible. We timed each handoff on the motor-command clock. That let us find where two missions diverged even when both eventually reported *parked*.

We validated the system with full Obstacle runs and repeated parking trials. The live-sign campaign exercised recognition and route selection across layouts. Repeating the same six-sign course let us measure how changes to braking and staging affected the transition from the third lap to a parallel park. We also held the route fixed when comparing how recording and perception loads affected command timing. [Live-decision model](../../models/simulink/#closed-loop-mission-simulation)

| Test | What the car or controller had to do |
| --- | --- |
| [Live-sign field campaign](german-final.md) | The car found the physical signs and chose its passing sides on board. It completed three laps and parked in 103 of 105 trials. |
| [Open Challenge with the larger physical island](#three-open-laps-around-the-14-m-island) | The car completed three laps and confirmed rest in 16.97 s in one drive. In a separate 18.31 s drive, floor odometry carried the estimate through a rejected LiDAR fit. |
| [Matched west-bay trials](#timing-on-the-moving-car) | The current car localised on board, drove the same test course twice and parallel-parked. The second drive added colour and depth processing. |
| [Run 2225a](#three-passes-and-a-first-attempt-park) | The car found its starting pose onboard and parallel-parked with known sign positions and virtual bay edges. Two cameras independently measured the stopped pose. |
| [Full-run parking handoff](#full-run-validation) | After three laps, the car brakes in the lane and uses its stopped pose to plan the reverse entry. The physical-sign rehearsals show the sequence with real signs and bay dividers. |
| [Open Challenge recovery](#open-challenge-motion-fallback-and-recovery) | With floor translation excluded, the car used LiDAR and gyro motion. A rejected wall fit in the second run triggered a brake followed by recovery. |
| [Startup replay](#isolating-the-bay-geometry) and [late-sign simulation](../driving-strategy.md#leaving-room-for-the-front-of-the-car) | Replay added bay-panel returns to the same recorded beams. Simulation changed the time of a sign observation and checked the resulting route and clearance. |

The archived v98 package also passed ten startup, obstacle and estimator checks and fourteen parking simulation checks. These exercise missed lane stops, loss of a fresh sample and stalled reverse arcs. Our repeated parking trials measured the complete manoeuvre on the mat. [Standalone parking trials](parallel-parking.md#recorded-bay-test-outcomes)

## From bay departure to parked

Our first west-bay comparison exposed how much depends on the first transition. At a 0.70 m/s route setting the car had to leave the virtual bay, join a lane 800 mm in from the outer wall, make three gate passes around a layout of virtual signs and return to parallel-park. We started the clock at the first enabled drive command above 0.10 m/s and recorded a separate time when navigation took over. A slow departure and a slow lap would otherwise look the same in the total.

| Trial in recording order | Bay departure | Navigation handoff to parking brake | First drive command to parked |
| --- | --- | ---: | ---: |
| 39694 · aborted | Stopped in the alignment hold. We ended the trial there. | — | — |
| b569d · unassisted | Entered navigation after 6.42 s | 33.02 s | 46.78 s |
| 7ffd2 · assisted | Entered navigation after 21.22 s, following a manual nudge | 32.95 s | 60.39 s |

Both completed runs made the three passes in almost the same driving time. In the assisted run the car waited 14.72 s at the lane-alignment check. The accepted lateral band ended at Y = 830 mm. Camera 2 put the axle at a median Y of 830.5 mm across 138 frames during the hold. The onboard estimate stayed near 832 mm with a heading around −10.3°, also just outside the ±10° heading limit. A small physical change at the handoff accounted for much more elapsed time than the difference between the two navigation intervals.

![Rear-axle position at the lane boundary and measured navigation speeds for the two bay-departure drives](../figures/integrated-bay-departures.png)

*The independent departure (b569d) and the assisted departure (7ffd2) reached the same applied duty ceiling of 33.344%. The lower panels align them at the handoff to navigation. Trial 39694 stopped before that handoff and therefore has no navigation trace.*

The speed trace exposed another problem with interpreting the total time. Both drives peaked at **33.344% applied forward duty**. We had changed a command-line limit in one speed controller while the active Drive/Brake lane controller kept its own ceiling. These trials therefore never exercised 40% applied duty. For the parked result we used ten settled Camera 2 frames per finish. The axle ended **8.0 and 11.5 mm** from target. Recording what reached the motor and what the field cameras saw let us distinguish the departure delay, the unchanged speed limit and the final parking accuracy. [Event times, optical positions and calculation](REPRODUCING.md#checking-the-integrated-bay-departures)

## Timing on the moving car

Once the car could drive from bay to bay, we wanted to know how much processing time was left for additional perception while it was steering. We used the same west-bay route in both drives to isolate the change in workload. In both runs the car localised on board and used the 60 ms command watchdog. For the second drive we added workers processing recorded colour images at 37.5 frames/s and depth inputs at 25 pairs/s. [Competition build and test settings](../../src/competition/)

| Observed on the car | Onboard workload | With image and depth workers |
| --- | ---: | ---: |
| Three laps | 31.30 s | 31.37 s |
| Full mission to parked | 46.24 s | 47.01 s |
| Sampled navigation-plan age, 95th percentile / maximum | 20.1 / 27.7 ms | 21.2 / 30.1 ms |
| LiDAR receipt to applied correction, 95th percentile / maximum | 25.7 / 27.6 ms | 30.3 / 40.1 ms |
| Maximum age at steering of the last usable wall match, timed from its sweep midpoint | 133.2 ms | 138.2 ms |
| Command watchdog expiries | 0 | 0 |

Both drives parked on the first final turn. Even the oldest accepted sweep in the loaded run left 61.8 ms before the 200 ms coast threshold. At a 0.90 m/s request, the speed controller reached its 40% duty ceiling on 1,770 of 1,794 samples in the first drive and 1,781 of 1,803 in the second. Median estimated speed at that request was 0.645 and 0.639 m/s. Holding the route and speed request fixed let us measure the timing cost of processing recorded colour and depth inputs while the car drove and parked. [Settings and measured distributions](../../src/competition/field-results.json)

### Timing with full recording

The heavier recording setup exposed pauses. In the earlier full-recording drive `a0f5a`, the Pi saved onboard images and raw sensor measurements while the two field cameras observed the run. The Pi also processed saved colour and depth images to add load. The car completed three laps and parked on its first final turn in **50.39 s**. During the laps it recovered from five stops triggered by localisation and one triggered when a motion command expired.

| Lap timing | Full-recording drive, 95th percentile / worst | Motor-inhibited replay of the same tape, 95th percentile / worst |
| --- | ---: | ---: |
| Sampled plan age | 282.6 / 567.6 ms | 47.6 / 77.1 ms |
| LiDAR map age at steering | 227.6 / 297.3 ms | 139.7 / 224.3 ms |

We replayed the recorded inputs with the motor disabled and the same added processing load. The live camera saw a stationary scene, and the external tracking service and field timing observer were off. The controller requested coasting on three cycles and logged no braking or watchdog expiries during the replayed laps. [Brake episodes and timing distributions](data/field-recording-load-2026-11-22.json)

## Three passes and a first-attempt park

To see what happened between a steering decision and a measured finish, we instrumented run 2225a from the west bay counterclockwise. The car established its starting pose onboard and followed four sign positions and colours entered in advance, with the bay edges represented in software. The current-motor car navigated from floor odometry and LiDAR. The external cameras could veto motion and recorded the axle independently for comparison after the stop. This arrangement let us follow a single mission from its first drive request to its settled pose.

| Run 2225a | Elapsed from first authorised nonzero drive request |
| --- | ---: |
| Handoff from west bay to navigation | 6.78 s |
| Lap-count gate crossings, one per lap | 16.29, 26.19 and 36.00 s |
| Brake requested for the lane stop | 37.70 s |
| Reverse entry begins | 37.91 s |
| Parked, first final turn, zero recorded parking faults | **44.65 s** |

The motion process ran 4,325 control cycles with valid commands. The oldest command was **41.4 ms** old at the output, within its **60 ms** deadline. At 10.91 s the car had travelled 126 mm since its last usable correction from the walls. A new sweep had arrived, but it took 80.8 ms from receipt until its correction was applied. The controller lowered the speed request to 0.35 m/s for one cycle and let the car coast. Speed fell from 0.686 to 0.450 m/s and recovered past 0.60 m/s about 0.35 s after the limit first applied. The navigation log shows no braking during that dip.

![Measured speed, command age and the short LiDAR-related speed limit during field run 2225a](../figures/field-2225a.png)

*Run 2225a. The upper trace follows the drive from departure to parked. The middle trace compares the age of each command with its expiry limit. The lower trace expands the speed dip at 10.91 s.*

After the brake command on the final turn, the floor sensor's gyroscope recorded another 4.9° of rotation. Using eight frames from each camera after the car stopped, we found the axle **4.4 mm** from target in Camera 2 and **27.3 mm** away in Camera 1. The two estimates differed by about 23 mm, mainly along the field’s Y axis. Placing the body outline at either estimate left it inside the open edge of the virtual bay. The onboard log retained all 1,760 frames, 7,192 OTOS samples and 769 LiDAR sweeps, with no drops reported. [Field configuration, controller source and offline calculation](field-2225a/)

## Full-run validation

After the third lap, navigation brings the car to a stop alongside the bay. The parking controller uses the measured position and heading at rest to choose a reverse entry. Repeating the full drive on the same six-sign course showed where we could shorten the approach while retaining the stop and clearance checks developed in the parking trials. [Recorded lap and parking events](data/obstacle-field-completions.json)

## Physical signs and bay dividers

We used the physical bay dividers to check the handoff from the third-lap stop to the reverse entry. On both drives, the car estimated its motion and controlled steering, braking and parking on board. The six-sign course includes the short red sign shown in the walkthrough, where the depth view explains how its height changes the required passing side. [Film and sensor evidence](../../video/#obstacle-film-and-sensor-evidence) · [Field layout and run records](field-recipes/)

| Selected clockwise runs with dividers | First drive command to confirmed park | Lane stop to parked | Final turn attempts |
| --- | ---: | ---: | ---: |
| `a1616` | 37.48 s | 5.88 s | 1 |
| `8eb24` | 40.09 s | 8.60 s | 1 |

The car completed four observation holds and three laps in each run. In `8eb24` the first pull-forward command logged a pose 13.6 mm to the side of the staging target. The controller allows a short straight trim only within 12 mm of lateral error. A direct reverse connector reconstructed from that pose exceeds the controller's 3.0 m⁻¹ curvature limit. The car moved forward to create space, then reversed to a staging pose from which it could complete the final turn. The [parking trace](parallel-parking.md#parking-sequence-and-handoffs) shows where that extra time went. [Recorded pose, reconstruction and archive hashes](data/obstacle-physical-rehearsals-2026-11-24.json)

## Three Open laps around the 1.4 m island

We wanted the car to carry speed around the larger island and still finish within the starting straight. For these trials we set a 0.50 m corner radius and installed a physical 1.4 m island. We timed the three lap gates on the Pi and ended the clock when the car confirmed rest. Camera 2 independently estimated the gaps between the body and the walls on laps two and three.

| Field drive | Speed request | Lap intervals | From first moving command to rest | Estimated minimum body gap to island |
| --- | ---: | --- | ---: | ---: |
| `f0d92`, gyro and LiDAR | 1.35 m/s | 5.84 / 5.29 / 5.45 s | 16.97 s | 62 mm |
| `ba288`, floor odometry and LiDAR | 1.24 m/s | 6.49 / 5.68 / 5.78 s | 18.31 s | 47 mm |

In the second drive a corner scan produced a wall fit just above the error limit. The car rejected the fit and used qualified floor odometry for six fast steering updates until the next usable wall reference. The car continued through the bend and confirmed rest after the third lap. [Event timestamps and optical measurements](data/open-physical-trials.json)

The Open film run `fdd7e` started on the right straight. Eight stationary onboard LiDAR sweeps located the rear axle at about (2475, 1220) mm with a heading of −90.2°. At a 1.24 m/s speed request, the three gate crossings came at 6.29, 12.07 and 17.95 s after the first authorised moving command. The controller confirmed the stop inside the starting section at **18.30 s**. The walkthrough shows how the recorded wall returns inform lane choice in the Open planner. [Film and recorded observations](../../video/#open-film-and-wall-evidence)

## Why the command has a deadline

A steady output rate only tells us how often the motor writer runs. We also need to know whether the command it reads is still authorised. In run 2cf37 the motion loop kept ticking about every 10 ms while command publication paused for 105 ms. The last command had already used about 26 ms of its 60 ms lifetime when it arrived. The car braked on lap three. Two whole-run replays parked without reproducing the interruption. We therefore kept the moving-car traces when comparing command timing and used replay to check the response when we supplied a delayed command.

In the next moving comparison, b5c4d, three navigation brakes followed expired commands. We also moved the car by hand during departure and during a lane-stop hold. The traces raised two separate questions. Could the next command reach the writer in time? And once braked, could the car recognise that it really had stopped? We kept the expiry limit, prepared the next packet outside the shared lock and placed the motion process and publisher on CPU 3.

For the second question, we added a check on displacement under continuous braking when the velocity reading remains biased. On replay it confirmed rest after 0.270 s of the recorded braked positions. Adding 20 mm/s of creep or leaving gaps in the samples prevented confirmation throughout the 1.5 s interval. In the physical run 2225a the ordinary velocity check passed after 0.21 s, so the new check never intervened. The moving trace shows the command margin under recording load. The response to biased velocity comes from replay. [Packet handoff and expiry](field-2225a/source/motion_process.py#L28) · [Braked displacement check](field-2225a/source/competition_parking.py#L299)

## Qualifying the pose at startup

The first steering decision depends on knowing the challenge, the direction of travel and where the car has been placed. The startup classifier uses stationary LiDAR sweeps to fit the outer side and end walls. The walls fix the car's position and which way it faces, while the bay panels identify the Obstacle configuration. We generated scans for 32 Open placements across four straights and both directions, and for four Obstacle starts in or near the bay. The Open cases cover four combinations of lateral position and corridor width with an initial heading offset of about 4.6°. Each test supplies three copies of one scan and requires the expected direction and both coordinates within 35 mm of the simulated pose. The test controls the geometry. The next comparison checks what happens when the bay panels are missing from a recorded start. [Packaged startup classifier](../../src/competition/src/prod/robot_core/international_start.py#L78)

### Isolating the bay geometry

The west-bay drive `30061` used a preloaded start. We had removed the two physical bay-end panels to leave room for the rear Optical Motion Tracking marker. When we replayed the 75 stationary sweeps without that preload, neither expected panel position had a median return count above zero. The original sweeps classified the bay in **0 of 66** overlapping ten-sweep windows. We then cast rays against the two missing panels along the original beam directions, retaining the nearer of the measured and simulated return for each beam. That single change produced the counterclockwise Obstacle bay classification in **66 of 66** of the same windows. Each window uses most of the previous window's sweeps, so the result isolates the missing geometry in one recorded start. [Window data and reproduction](REPRODUCING.md#checking-the-late-sign-and-bay-start-comparisons)

We replayed the same recording with the automatic start classifier enabled and the preset layout removed. The earlier candidate kept counting scans after the recorded car began to move. It selected Open 2.33 s into that motion, when the displayed speed was 0.106 m/s. These were offline replays with propulsion disabled. The revised classifier saves the pose where the car is waiting to start. It compares both the pose when a scan was measured and the newest floor-odometry pose with that saved start. Movement beyond 3 mm or 1°, stale odometry, or a tracking fault discards the accumulated evidence. On the original tape it kept waiting. In the panel intervention it locked the bay after 0.60 s of usable scans. [Stationary qualification and reset](../../models/simulink/full-mission/runtime/src/prod/robot_core/perception.py#L7481-L7506) · [Recorded startup results](data/route-and-startup-checks.json)

### Recovering a qualified pose

At low speed the car can be physically at rest while the estimator is still correcting its map position. Treating that correction as wheel motion would corrupt the speed feedback just when we need to know whether it is safe to reverse. We keep a separate speed estimate and apply each accepted wall fit at its sweep midpoint in the pose history. In the parking estimator a single fit can shift either map coordinate by up to 2 mm. A recent agreeing fit can raise the limit to 5 mm. We spread the shift over 55 ms. [Comparison of position correction limits](parking-translation.md)

We replayed OTOS and LiDAR data from one parking run at the original rate and checked that the program held the brake until the position estimate passed its startup checks. We then marked the floor sensor’s distance measurements unreliable for 0.60 s. During the gap the estimator could use the gyroscope and LiDAR, and it returned to its normal estimate after the floor readings recovered. If all motion and field references are lost together, the car has to stop until it can establish a reliable position and heading again.

### Open Challenge motion fallback and recovery

We tested the same principle at driving speed in a later Open Challenge development build. We used Optical Motion Tracking to set the stationary starting pose, then supplied only onboard LiDAR ranges and gyroscope readings for the moving estimate. This let us see whether the car could steer and regulate speed through a full run with floor translation excluded. With a 1.40 m/s request, run `abcbf` completed three laps and reached confirmed rest. All 1,764 propulsion ticks used the LiDAR-and-gyroscope speed estimate, which peaked at 1.424 m/s. The oldest accepted LiDAR sweep used at steering was 150.9 ms old. The whole run took 21.96 s from the start trigger, including startup. From the first planner request above 0.20 m/s it took 18.11 s.

On the tighter line in run `92304`, the measured LiDAR points were too far from the fitted walls for the estimator to accept the result. The position uncertainty then crossed its limit and the motion process braked. The next fit passed 66 ms later. The trace shows 0.43 s between the first applied brake and the return to propulsion after the updated pose qualified. The car completed all three laps and stopped in the finishing section. The brake came from localisation, while the command watchdog stayed active throughout. Both rehearsals used a physical 1 m island and a route planned around a 1.4 m modelled island. [Timing, configuration and source records](data/open-lidar-gyro-2026-11-24.json)

## Checking the Open route against the body outline

For the first integration route we kept the rear axle in an outer lane and used fixed corner waypoints. A clear axle path can still take the nose across an inner corner. We rotated the car's outline to match its heading at every sampled pose on each planned loop. We then found the two closest points on that outline and the 2 × 2 m island, counting contact or overlap as zero clearance. At the outer boundary we measured the gap from the nearest part of the body to a wall.

| Planned loop | Sampled poses | Minimum body-to-island gap | Minimum outer wall gap |
| --- | ---: | ---: | ---: |
| Clockwise | 274 | 123.9 mm | 167.4 mm |
| Counterclockwise | 273 | 123.9 mm | 167.4 mm |

![The v98 clockwise Open route with the nearest points of the rotated body outline and island at the limiting sampled pose](../figures/v98-open-clearance.svg)

*The red segment measures directly from the inner island corner to the body outline at the limiting sampled pose.*

These values describe the sampled plan. The same export gives a lower bound of 46.4 mm if an axis-aligned rectangle is put around the body at every pose. That rectangle includes empty space towards the island corner, which explains the smaller value. The [width-adaptive Open tests](open-layout-matching.md#recorded-route-changes) show trajectories from the width-adaptive controller. [Route samples and calculation](REPRODUCING.md#checking-the-v98-open-route)

## Choosing when to slow for parking

Our first clockwise parking rehearsals showed why a successful park can still be worth investigating. We drove the physical car on an empty field with six virtual signs supplied to the planner. In run `e022c`, the parking speed limit remembered the lowest speed requested around the last bend. That kept the target low even as the car straightened. It fell below 0.45 m/s while the car was still turning, roughly a metre of estimated travel before the lane stop.

We changed the approach to use the remaining route distance to decide when to slow. The revised approach lets the car carry speed out of the bend while reserving braking distance and a short final segment at low speed. To see whether that was what the car actually did, we measured from the first logged parking-approach request below 0.45 m/s to the first lane-stop command. We also checked the onboard speed when the brake was requested.

| Clockwise rehearsal | Time from low-speed request to lane stop | Speed at lane brake |
| --- | ---: | ---: |
| `e022c` · previous approach | 3.26 s | 0.149 m/s |
| `f42a1` · distance-based approach | 1.08 s | 0.150 m/s |
| `439c6` · distance-based approach, revised corner speeds | 1.04 s | 0.150 m/s |

All three drives parked on the first final turn. The later slowdown and low speed at the lane brake carried over to the third run. The [event samples](clockwise-parking-approach.csv) give the planner and command timestamps on the same Pi clock, the onboard brake speed and the hashes of the source records.

[Continue in the journal · 11. Chassis assembly](../../README.md#11-chassis-assembly)
