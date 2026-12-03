# 3. Onboard software and localisation

[Engineering journal · Contents](../README.md#journal-contents)

The car has to aim for the next straight before it leaves the corner. If it has already seen a traffic sign there, it needs to remember where the sign stands and which side to pass on, even after it moves out of view. We store that information in a map whose coordinates stay fixed to the field. To put a new observation on that map, the car also needs to know where it was and which way it was pointing when it observed the sign. We describe the car's *pose* by the position of its rear-axle midpoint and the direction the car faces. The planner uses that same point for the route, and we can draw the outline of the car around it to check how much clearance the body has.

These tasks need different update rates. A confirmed sign can stay on the map for several laps. The estimated pose has to follow the car around every turn, and steering has to run on schedule even when the next LiDAR sweep is still being processed. On the Raspberry Pi 5, a dedicated receiver dates each LiDAR sweep, the localisation process estimates the car's pose, and the mission process uses the map and pose to plan the route. A separate motion process follows that route and is the only part of the program that writes to the steering servo and motor driver.

![Onboard data flow from wall returns, floor motion and camera observations to the authorised route and actuator outputs](figures/onboard-software-flow.svg)

*Data flow in the west-bay timing build. Solid arrows carry sensor observations or navigation data. Dashed arrows show where the field supervisor and the planner's proposed action enter the checks that authorise motion.*

## Sensor processing and control

Each LiDAR beam measures a distance in a known direction. In one sweep, rows of measured points trace the walls, and a small group of neighbouring points in the driving lane can indicate a traffic sign. We use the walls, whose geometry we know, to estimate where the car is. Only then do we place candidate signs on the map and check their colour. This keeps changes in the car's estimated pose separate from decisions about where the signs stand.

### Localisation from floor motion and walls

On a straight, the distance to a side wall and the angle at which the scanner sees it tell us the car's sideways position and heading. As the car moves parallel to the wall, both measurements stay the same. An end wall provides a reference for how far down the straight the car has travelled. Between these wall observations, the floor-facing Optical Tracking Odometry Sensor (OTOS) measures movement across the mat by tracking its surface texture. Its gyroscope measures how quickly the car turns. These readings let us update the pose between sweeps. Errors accumulate as we add up the measured movement, so we use the known positions of the walls to correct that drift.

A sweep takes about 67 ms at 15 revolutions per second. At 1 m/s the car moves 67 mm during that sweep, so the scanner measures successive points from different positions. The problem is largest in a turn, when the scanner's heading also changes. Plotting every point as though it came from one pose distorts the apparent shape and spacing of the walls. To correct this distortion, we *deskew* the sweep. The receiver puts the scan start and beam intervals on the same clock as the car's motion estimate. We place each point using the estimated pose at the time its beam was measured, then express the points together as viewed from the pose at the middle of the sweep. The wall fit therefore describes the car at that midpoint. [Receiver timestamps and beam timing](../src/competition/src/prod/robot_core/lidar_source_process.py#L12-L27)

We checked deskewing against opposing walls because their separation is fixed even when the scanner moves. We replayed the same returns three ways, with a single pose for the whole sweep, with the beam times in order, and with those times reversed. We fitted each wall as a separate line and compared the apparent width with the known width of the field.

![Independently fitted outer-wall lines from one measured sweep under three beam-time projections](figures/lidar-wall-pair-example.svg)

*An example sweep at 1.73 m/s measured by Optical Motion Tracking. The panels show the same retained points before motion correction, with beam-time correction and with the beam times reversed.*

Across 479 paired sweeps from six recordings at optical speeds of at least 1.4 m/s, the 95th-percentile wall-separation error fell from **45.4 mm to 13.0 mm** with beam-time correction. Reversing the time order raised it to 90.7 mm, which also checked that the correction used the direction of motion correctly. A common shift of both fitted lines would leave their separation unchanged. To check position on the mat separately, we compared the onboard estimates with the rear-axle trajectory from the field cameras. On the last lap of one supervised four-lap run, at a measured steady median speed of 1.23 m/s, the median position disagreement was **232 mm** for OTOS alone and **25 mm** for the combined estimate, using the same recorded floor motion and optical reference. [Wall-pair experiment](testing/lidar-motion.md) · [Independent lap comparison](testing/localisation-development.md#lap-tests)

The wall fit takes time to calculate. By the time it is available, the car is already farther along the route. The estimator compares the wall-based position with the position it saved for the sweep midpoint, corrects that earlier estimate, then reapplies the motion measured since the midpoint to recover the current pose. When floor motion is reliable, we limit how far one wall fit can shift the position. We allow a larger correction when recent fits agree about which way and how far to move it. This keeps one misleading fit from sending the steering controller towards a position the car never occupied. [Midpoint update and agreement check](../src/competition/tools/measurement/integrated_localization.py#L277-L320)

### Two floor sensors at one reference point

The floor sensor has to keep measuring when the car crosses a patch of mat that is hard to track. With two OTOS units on opposite sides of the chassis centreline, the sensors read different strips of the mat, so one can supply motion when the other loses a reliable reading. In a turn, the outside unit travels farther even when both are working correctly. To tell that expected difference from a fault, we use each unit's mounting position and angle to express its motion at the rear-axle midpoint. The readers timestamp their measurements on the Pi's clock so we can compare the same time interval. With both readings fresh and consistent, we average them to reduce the effect of noise from either strip.

The Pi reads both units over I²C, a bus that identifies devices by address. The two units have the same fixed address, so each uses a separate bus and an independent reader. If one reader stalls or reports unreliable movement, the software can continue with the other unit's qualified readings. It adds each new movement to the existing estimate, preserving the car's position when it changes sources. If the readings disagree and neither source can be ruled out, the software withholds the disputed motion. When the gyroscope readings still qualify, they remain available to the LiDAR-assisted estimator. The same map and command checks govern how long the car can keep moving. [Dual-sensor setup](../config/pi5/#second-otos)

### Obstacle state and control

We first measure the direction and distance to a possible sign with the LiDAR. The upward-facing fisheye camera sees all the way around the car, so we use the measured direction to find the corresponding patch in the camera frame closest in time to the range measurement. Once the colour check confirms red or green, the candidate's range, direction and the car's estimated pose locate it on the field map. The planner now knows which side to pass. For example, the last sign before a corner can require an outside entry while the first sign on the next straight requires an inside exit. Remembering both sign positions lets us plan that change across the corner even if the two signs were confirmed in different sweeps. [From bearing to passing side](driving-strategy.md#from-bearing-to-passing-side)

## From the mission command to the PWM outputs

At 100 Hz the motion process is scheduled to update the steering and motor every 10 ms. A wall fit can take several of those intervals, so we moved scan reception and fitting out of the loop that writes the outputs. Floor motion is different. Steering needs the latest floor readings on nearly every update. We tried putting floor-sensor acquisition in another process as well. On the stationary car, that reduced the 99th-percentile gap between consecutive reads from 10.89 to 7.38 ms. On the moving car, the reader still produced 150 samples/s, while the steering process received about 138 samples/s and the queue dropped 427 readings. By the time steering submitted an output, the associated floor reading was up to **117.4 ms** old for 95% of the samples. Measuring the age at the output showed a delay that the sensor's read rate alone did not reveal. [Floor-sensor timing comparison](testing/control-timing.md#floor-motion-and-steering)

We put floor-motion acquisition, short-term pose updates, steering and speed control in the same motion process to remove that transfer. The mission process sends the path to follow and the target speed. The motion process uses its latest qualified pose to calculate steering and its velocity estimate to adjust the motor duty around the calibrated value. The Pi's hardware pulse-width modulation (PWM) peripheral keeps issuing the programmed pulses between updates. The motion process therefore checks whether it still has permission to drive and actively requests braking when that permission expires. [Motor calibration and applied duty](testing/drivetrain.md#competition-speed-feedforward)

If two speed requests arrive before the next output update, the writer needs the newest one. A stop can also arrive in that interval, followed by another speed request. To make sure the writer sees the stop, the sending process copies the last stop and a counter that changes on each stop into every new request. It prepares the data in shared memory and takes a short lock to make the completed request visible. The writer checks the trial supervisor and safety inputs independently of the route calculation, so closing the supervisor can still stop a trial while the planner is busy. [Latest-command handoff and stop handling](../src/competition/src/prod/robot_core/motion_process.py#L28-L83)

**Code · Check motion permission and preserve a stop.** [Release source](../src/competition/src/prod/robot_core/motion_process.py#L196-L205)

```python
now = time.monotonic()
f = self.frame
reason = self.veto_reason(now)
if reason:
    return veto_command(stopped(reason, self.last_cmd), reason)
# A new output cycle still needs a valid authorisation.
if not f or now < f["issued"] or now > f["valid_until"]:
    return self.command_timing(stopped("mission_command_expired", self.last_cmd), now)
# Apply an intervening stop even if a newer speed request is available.
if f["stop_seq"] != self.stop_seq:
    self.stop_seq = f["stop_seq"]
    return dict(f["last_stop"])
```

### Time limits and recovery

A new speed command tells us the planner is running. It cannot tell us how old the underlying wall measurement is or how long the writer may safely apply that command. We track all three times separately. We initially limited how far the car could travel between usable wall observations. That distance is itself measured by floor odometry and accumulates more slowly at low speed. We now use the time since the wall observation to limit how long the steering can rely on it. The distance still helps us work out what happened when reviewing a drive.

| Check at the car | What it controls |
| --- | --- |
| Age of the last **accepted wall fit**, timed from the sweep midpoint | With usable floor motion the car can continue on the relative estimate between fits. At **200 ms** the field build requests coasting when that estimate still qualifies. At **300 ms** it rejects the stale estimate and brakes. A newly accepted fit can restore map support, subject to the other pose and motion checks. |
| Age of the **navigation plan** | Steering can keep following the most recent reference while it is valid. A freshly transferred motion packet carries the original plan deadline, so it cannot make an expired route decision current again. |
| Validity of the **motion authorisation** | The **60 ms** watchdog bounds how long the actuator writer can use the issued command. If the checks that allowed motion used older sensor data, the field supervisor can set an earlier deadline. The output process checks both the deadline and independent stop inputs. |

We exercised the timing boundaries on the desktop by ageing an accepted wall fit while feeding fresh odometry. The estimator allowed relative motion at 199 ms, requested coasting at 200 ms and rejected the stale estimate at 300 ms. It accepted the next fresh fit, which tested the return path as well as the brake threshold. [Estimator boundary check](../src/competition/check_map_support.py)

In the earlier distance-limited field run 2225a, one sweep took 80.8 ms from receipt to application. The longest interval between authorised output cycles was 14.4 ms. The oldest motion command across 4,325 authorised cycles was **41.4 ms**, leaving 18.6 ms to expiry. The localisation guard briefly requested coasting while the command watchdog still had margin. The car recovered speed, completed three laps and parked. [Recorded field run](testing/field-2225a/)

In a later Open Challenge rehearsal, we deliberately disabled OTOS position and travel feedback and kept its gyroscope. The car used LiDAR wall observations and measured turning rate to estimate how it was moving, including its forward speed. It completed three laps and came to rest **18.11 s** after the planner first requested more than 0.20 m/s. All 1,764 propulsion updates used the LiDAR-and-gyroscope estimate for speed feedback. A second drive on a tighter line briefly lost a qualified pose after the estimator rejected a wall fit. The car braked, a fresh fit passed the geometry check and propulsion resumed once the estimate and command qualified again. [Open Challenge fallback and recovery](testing/international-integration.md#open-challenge-motion-fallback-and-recovery)

## Challenge sequence

The planner needs the challenge, starting pose and direction before it can choose where to steer. In competition mode the start switch begins the stationary LiDAR check. The controller fits the long side and end walls to place the car on the field and work out which way it faces. It checks for the short parking-bay panels to distinguish an Obstacle start from an Open start. Once the pose qualifies, an Open run can join its first straight and an Obstacle run can turn out of the bay. [Startup observations and replay](testing/international-integration.md#qualifying-the-pose-at-startup)

| Challenge | How the mission progresses |
| --- | --- |
| Open | The adaptive planner begins on the outside line and measures corridor widths on lap one. A confirmed wide straight can use the shorter inside line. The preset-route profile follows a previously checked line. Both count three laps from field position and stop inside the starting section. |
| Obstacle | On the first lap, confirmed signs set the passing side at their gates. The controller can hold while it gathers evidence for an unknown section. The following laps reuse the route. After the third lap, the controller stops alongside the bay and uses the measured pose to start parallel parking. |

The validation campaign exercised live sign recognition across layouts. The west-bay timing trials held the sign map fixed to compare processing load. The film walkthroughs follow the same control sequence from starting pose to finish, with the wall observations in Open and the sign observations and reverse entry in Obstacle. [Live-sign validation](testing/german-final.md) · [Challenge walkthroughs](../video/)

## Configuration and diagnostics

To compare two drives, we need to know which calibration and controller settings each one used. Changing the motor calibration changes the duty needed for the same speed, and moving a floor sensor changes how its readings are referred to the rear axle. We keep the standard actuator settings in `DriveConfig`, application defaults in `perception.py` and run-specific settings in the field launcher. The source manifest records the code and calibration for the west-bay tests. During development we use the web display to inspect the car's current map and record timestamped decisions and outputs for later analysis. For the west-bay timing pair, we turned off the display, external tracking and raw recording to isolate the two processing loads. [Source and setup](setup.md#source-and-build-reference)

### Module responsibilities

| Source in the field build | Role |
| --- | --- |
| `lidar_source_process.py`, `localization_process.py`, `competition_estimator.py` | Receive and date the scans. Combine wall fits and floor motion into a pose for steering. |
| `perception.py`, `cammanager.py` | Maintain the mission and sign state. Buffer camera frames and classify the patch associated with a LiDAR observation. |
| `navigation_global.py`, `navigation.py`, `corner_waypoints.json` | Construct the route and speed limits from lanes, gates and stored corner waypoints. |
| `motion_process.py`, `drivebase.py`, `hw_pwm.py` | Check authority, follow the reference, apply the motor and steering calibrations and own the hardware outputs. |
| `competition_parking.py`, `parking_control.py` | Sequence the parking manoeuvre and control the drive effort and braking at low speed. |

## Test programs

When steering responds late, we want to know where the delay occurs. We log when the observation was made, when the calculation finished and when the actuator received the resulting command. A replay preserves both the observation and availability times so it cannot give the controller a wall fit before the real car could use it. Camera recording has its own source of delay. A separate writer saves frames from a fixed number of shared-memory slots. If the writer falls behind and all slots are occupied, acquisition skips saving that frame and records the gap. We can then tell a drop in the recording apart from a late result used by the car. [Frame-writer handoff](../src/competition/tools/measurement/process_writer.py#L230-L292)

### Timing under load

We checked the architecture on the moving car because a replay can preserve input order while missing some of the work of a live drive. During a full-recording run with additional image and depth processing, the car recovered from five localisation stops and one command expiry before parking. A motor-inhibited replay of that tape did not reproduce the stops. The replay used a stationary camera scene and omitted the external tracking service and field timing observer.

We repeated the route with the same recording and processing workload and disabled encoder edge acquisition. The median interval between LiDAR arrivals stayed near 67 ms, while the 95th-percentile delay from scan receipt to accepted correction fell from **155.9 to 56.4 ms**. Lap coast requests dropped from 389 to zero. The logs also record one command expiry in each drive, at different points in the mission. This comparison supported keeping encoder acquisition off in the field build that uses OTOS for speed feedback. [Encoder-on and encoder-off field traces](../models/simulink/mission-timing/README.md#what-happened-on-the-car)

We then ran the matched west-bay pair without raw recording or external tracking to compare the added perception work itself. With workers processing saved colour images at 37.5 frames/s and recorded depth at 25 pairs/s, the 95th-percentile plan age went from 20.1 to 21.2 ms. Neither drive expired a command. Both results describe a known layout, and the recorded inputs let us vary the workload independently of sign placement or visibility. [Moving-car timing and full-recording comparison](testing/international-integration.md#timing-on-the-moving-car)

Optical Motion Tracking provides a separate observation of motion. In the supervised circle tests it supplied the stationary starting pose and a way to stop the car. During the drive, the estimator used OTOS increments, gyroscope readings and delayed wall fits to update the axle pose. The moving optical positions were reserved for comparison afterwards. In the integrated run 2225a the car also established its starting pose onboard. The cameras could still veto motion in that experiment, and we used their measured trajectories to compare the parked pose. [Measurement and replay tools](testing/measurement-system.md)

[Continue in the journal · 4. Route planning and steering](../README.md#4-route-planning-and-steering)
