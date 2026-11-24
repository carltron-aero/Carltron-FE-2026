# Motor and drivetrain tests

Before changing motors, we ran a duty sweep to establish what the original motor and retained gear pair could deliver. Higher top speed was one reason for the change, but we also needed to know what would happen at low speed. Starting from a parking position and making small corrections would become difficult if the new motor only worked well once the robot was already moving quickly.

We first measured the original motor in coarse duty steps, then filled in the range in one-percentage-point steps before fitting the Pololu #4841. Optical Motion Tracking gave us a separate measurement of distance and speed. We applied the same steady-window criteria to each leg and retained 50 of the 51 forward observations. The curve covers the duty sweep as the packs discharged.

## Recorded driving distance

We counted a challenge attempt from the first powered movement through parking or its final stop as one drive. A calibration sweep contributes one drive for each separately commanded leg that moved the car, including a recorded powered return leg. A continuous multi-lap pilot is one drive. An interrupted drive counts if we recorded at least 30 mm of movement. Stationary, simulated and lifted-wheel tests fall outside this count.

We integrated absolute measured speed over each powered run and the nearby braking or coasting intervals. We used optical floor speed where available and the controller's measured speed feedback for runs with a reduced log. We skipped sampling gaps above 0.2 s and optical samples more than 160 ms old where the log recorded the sample age. For sweep legs we used the logged path length or measured displacement. For parking legs preserved as endpoints we used the straight-line separation of the measured positions. We used run identifiers, overlapping robot timestamps and matching CSV sample prefixes to avoid counting archive copies twice.

| Recorded drive type | Drives | Estimated distance |
| --- | ---: | ---: |
| Field and development runs | 833 | 14,731 m |
| Calibration legs | 1,115 | 1,417 m |
| Continuous curve pilots | 82 | 1,865 m |
| Separate parking-test legs | 66 | 49 m |
| **Total** | **2,096** | **18,062 m** |

The [drive ledger](data/drivetrain-exposure.csv) covers the usable measurements recovered across the development programme. Unrecorded runs and captures without usable motion data fall outside the estimate. The total covers several drivetrain configurations and describes the car's recorded use over the season.

During drivetrain endurance testing we estimated more than 12 km of driving and recorded an increase in drivetrain play below 2%. The recovered runs from that campaign are already part of the season total above. In the current bench check the car rocks about 3 mm between the two directions of torque take-up, including play in the motor gearbox and the external gear mesh. The earlier geared differential had more free play in our workshop checks. The tooth photographs record the condition of the retained gear pair.

## Motor and encoder checks

For the first motor checks, we lifted the wheels and ran a sequence of duty values with the original motor. We then repeated it with the replacement. We also tested the replacement while it was only connected by its cable, before installing it. This let us check its direction and encoder first, then look at how fitting it into the drivetrain affected the result.

The new encoder reports a different number of counts per revolution, so we had to change the conversion before comparing shaft speeds. We also kept track of invalid transitions and missing events. The conversion for the original motor comes from our earlier calibration and hasn't been independently verified against its physical encoder resolution.

![Encoder-derived gearbox speeds with both motors installed and the wheels lifted](images/raised-motors.png)

The filled points come from windows with clean quadrature signals. Hollow points have recorded transition or sequence errors, so their converted speeds are less trustworthy. The replacement reaches a substantially higher gearbox speed with the wheels lifted. To find out how much of that we can use on the field, we still need the ground tests.

These runs didn't measure torque, efficiency or supply voltage. We also kept the existing 3.3 V encoder supply, which is below the replacement encoder's specified minimum. It decoded successfully in some windows, but that alone doesn't establish that the supply is adequate in all conditions.

## Starting duty and hold duty

In the first ground sweep, the replacement didn't produce relevant vehicle movement at 50–53% duty and started moving clearly at 54%. We then measured the transition more closely. For each value, we tried starting from rest and compared it with reducing to that value after an initial drive phase. We call the latter the hold test.

At 53.0%, the start test stayed essentially still, while the hold test moved at about 0.44 m/s during the evaluation window. Some of the intermediate start values also failed to get the robot moving. This meant we couldn't describe starting behaviour with one exact duty threshold.

![Paired start and hold measurements, and early versus late low-duty motion](images/start-hold.png)

The left plot shows the 22 start and hold tests from 53.0 to 54.0% in 0.1-point steps. We then tried hold values from 45.0 to 49.0% in 0.4-point steps, with an initial drive phase of about 0.3 s. These are shown on the right. We compare an early and a late window because a low speed just after reducing duty can also mean the robot is slowing to a stop. At 46.2%, it falls from about 0.15 m/s to approximately zero. At 46.6%, it stays near 0.15 m/s.

To try to get below that range, we tested alternating drive with coasting or braking. At an 18 cm/s target, Optical Motion Tracking measured an average of about 22.2 cm/s for drive/coast and 18.0 cm/s for drive/brake. We could also get lower average speeds, but the motion wasn't necessarily steady. At the 10 cm/s target, only about 4% of evaluated optical samples in the brake test were within the target band. We chose to calibrate steady rolling and launch effort separately for parking.

## Battery comparison

The H-bridge uses pack voltage. If the same PWM duty produces less speed under a different supply condition, feedback has to make up the difference. In the v50 controller, the integral term could add up to four percentage points of duty and the total command had a separate 75% ceiling. The first pair had already been used for roughly 2.5 hours of testing when the car fell short of the requested speeds. We repeated the runs with freshly charged packs before changing the controller, using the same speed and mounting profiles and the same Optical Motion Tracking evaluation.

| Speed setpoint | Original packs | Fresh packs | Comparable trials |
| --- | ---: | ---: | ---: |
| 0.70 m/s | 0.624–0.632 m/s | 0.707–0.711 m/s | 2 |
| 0.90 m/s | 0.804–0.807 m/s | 0.927–0.928 m/s | 2 |

Across the four comparisons, median absolute speed error fell from **0.085 to 0.019 m/s** after the pack change. With the original packs, the integral term spent **59–94%** of the samples in each steady window at its upper limit. At the 0.90 m/s request, the median applied duty was about 66.3% with the original packs and 60.8–60.9% with the fresh packs. Both sets stayed below the 75% output ceiling in the four windows. The fresh-pack runs needed less duty and none of their samples reached the integral limit.

![Each of four target-speed trials shown before and after the pack change, comparing signed optical speed error and the fraction of control samples at the integral limit](../figures/v50-battery-response.svg)

*Each line connects the same requested speed and repetition across the two pack conditions. The right panel counts controller samples in each steady window.*

The two 1.10 m/s fresh-pack legs ended before the minimum steady-window duration and are outside the comparison. We ran the comparison in successive blocks and recorded the operator's pack change. The traces show where the controller ran out of steady correction and why we repeated the supply condition before changing its limits. [Window samples and calculation](REPRODUCING.md#checking-the-battery-comparison)

## Competition speed feedforward

The original table described the original motor and PWM scheme. We saw the cost of carrying it forward in a commissioning run after the motor change. At a 0.38 m/s request the lookup returned 73.4%. With OTOS already reporting 0.918 m/s at an age of 14 ms, the speed correction reached its negative eight-point limit and the bridge still applied 65.4% Drive/Coast duty. OTOS reached 0.94 m/s in that run. [Saved measurements and run reference](data/competition-drivetrain-commissioning.json)

We fitted the current motor's rolling response to completed PWM writes and OTOS speed from 124 segments across 27 parking campaigns. Holding out six complete campaigns gave 756 comparisons at a 240 ms horizon. The 95th-percentile speed prediction error was 0.201 m/s if we held the last measured speed, 0.076 m/s for the linear fit used in feedforward and 0.066 m/s for a fit with additional speed-dependent terms. The controller uses the linear fit to map requested speed and acceleration into duty. With zero requested acceleration, it gives about 21.3% at 0.38 m/s and 47.9% at 0.90 m/s before feedback and the duty limit. In Drive/Brake the H-bridge alternates powered drive with braking, so these duty values describe a different switching pattern from the old Drive/Coast table. [Held-out prediction scores and coefficients](data/competition-drivetrain-commissioning.json)

In a separate Simulink replay, the same recorded speed caps drove each controller. Across 504 terminal samples per controller, the 95th-percentile speed error was 0.089 m/s for the baseline and 0.013–0.021 m/s with the target model across three assumptions about short brake pulses. This measures speed tracking with the recorded caps held fixed. [Replay setup, controller and traces](../../models/simulink/parking-control/)

The west-bay launcher selected the target model and applied its 40% forward duty limit in the active Drive/Brake controller. The controller adds bounded proportional and integral feedback. When the car exceeds the forward request it can switch to coasting or braking. Reverse uses the low-speed baseline controller, and dedicated parking phases use their own calibrated effort. [Field launch arguments](../../src/competition/tools/measurement/competition_integration_run.py#L68-L77) · [Feedforward calculation](../../src/competition/src/prod/robot_core/parking_control.py#L68-L79) · [DriveBase policy and output limits](../../src/competition/src/prod/robot_core/drivebase.py#L1427-L1519)

| West-bay run | Lap speed request | Median onboard speed at that request | Command samples at 40% duty |
| --- | ---: | ---: | ---: |
| Onboard workload | 0.90 m/s | 0.645 m/s | 1,770 of 1,794 |
| Added recorded image and depth processing | 0.90 m/s | 0.639 m/s | 1,781 of 1,803 |

Both runs completed all three laps and parked on their first final turn. They used onboard speed estimates with the encoder and Optical Motion Tracking off. The frequent saturation explains why the requested ceiling alone is a poor description of the speed achieved. The earlier fresh-pack comparison above measured a different controller, with a different duty limit and independent optical speed. [Saved field distributions](../../src/competition/field-results.json) · [Integration settings and run timings](international-integration.md#timing-on-the-moving-car)

## Low-speed validation with the current motor

In the fixed-effort reverse test we primed the Pololu into reverse motion and then held a fixed Drive/Brake effort. At 7% the car stopped. At 8% the two runs behaved differently. At 9% the optical position slopes were **0.156 and 0.147 m/s**. Both 9% legs reached the one-metre distance limit before the four-second hold finished. These measurements establish motion near the 0.15 m/s target in that interval. The parked and rolling settings are calibrated separately for each manoeuvre because steering load, direction and pack condition affect the required effort. [Per-leg observations and source checksum](data/international-drivetrain-validation.json)

The matched reverse-launch comparison used the same clockwise demo profile on the mat, with software-defined signs and bay boundaries. In the repeat we fitted freshly charged packs and rebooted the Pi. The motor bridge used Drive/Brake in both runs. For the reverse-entry speed and duty medians, we retained powered command samples at the −0.15 m/s request with onboard longitudinal speed above 0.035 m/s in magnitude. That describes the rolling portion of entry. The first-5-mm time still includes all launch delays and any retries.

| Reverse-launch run | First reverse request to 5 mm | Median rolling reverse speed | Median rolling duty | Lane stop to parked |
| --- | ---: | ---: | ---: | ---: |
| Earlier, `7f7f1` | 6.62 s | 0.117 m/s | 13.3% | 14.70 s |
| Charged packs, `6a978` | 0.17 s | 0.121 m/s | 14.5% | 5.66 s |

The charged-pack repeat moved on the first reverse request. The earlier run eventually parked after six reverse-entry retries. The change was mainly in starting from rest. The recorded 0.121 m/s is the achieved median during the loaded entry with a 0.15 m/s request.

## Sustained speed on a curve

We used a 1.10 m radius circle to give the current motor several seconds under load at each speed. A short straight would have spent more of the test accelerating and braking. We increased the request from 2.10 to 2.20 m/s after two measurement laps and used the PWM trace to see how much additional drive the controller could still command. Camera 2 tracked the rear axle for the speed comparison. Moving camera poses were kept out of the navigation estimate.

![Measured camera speed, requested speed and applied PWM on the four v100 measurement laps and the interrupted finishing lap](../figures/circle-v100-speed.svg)

*v100 experiment. Camera speed uses one-second windows. Vertical lines mark the lap boundaries and the dotted line marks the forecast stop.*

| Lap | Requested speed (m/s) | Median optical speed (m/s) | Median applied duty | Steady time at ≥99.9% duty |
| --- | ---: | ---: | ---: | ---: |
| 1 | 2.10 | 2.158 | 95.7% | 5.2% |
| 2 | 2.10 | 2.153 | 94.7% | 0.0% |
| 3 | 2.20 | 2.195 | 98.8% | 28.4% |
| 4 | 2.20 | 2.193 | 98.9% | 24.9% |

The two faster laps sustained about **2.19 m/s** by the camera estimate, with applied duty near the ceiling for about a quarter of the steady-speed interval. That left little room to raise duty under the same conditions. The camera speeds use the inferred frame cadence. The laps shared the same surface, packs and sensor setup.

All four measurement laps completed. The additional finishing lap ended about 2.71 m before the planned home point. The stopping forecast fell just below its 0.22 m clearance threshold, which triggered the stop. That threshold applies to predicted clearance along the stopping path. [Lap samples and calculation](REPRODUCING.md#checking-sustained-speed)

## Braking tests

During the faster tests, the robot sometimes travelled much further than expected after braking. We initially looked for a software or sensor problem, but then found a loose wheel mounting. After tightening it, we repeated the measurements and kept the earlier runs separate.

We also observed the rear wheels locking during hard braking, with the robot sliding and turning as it stopped. Even with the wheel mounting fixed, this could produce a large heading change. In that situation, wheel rotation no longer tells us how far the vehicle is moving, which makes the optical comparison particularly useful.

![Full braking compared with a brief pulsed braking phase](images/braking.png)

We tried a small braking comparison at 70 and 75% drive duty. One version applied full braking immediately. The other started with a 60 ms pulsed phase and then applied full braking. We collected seven trials, with two per group except for one pulsed trial at 75%.

The pulsed version increased the median distance from the brake decision to the stop from about 15.9 to 19.1 cm at the lower duty, and from 20.2 to 24.9 cm at the higher duty. The initial speeds were similar but not identical. We didn't find a useful stopping improvement, so we continued with full braking for these tests. The pulse sequence didn't detect wheel slip and wasn't an ABS controller.

The new motor gives us more speed, but using it also depends on localisation and control keeping up. We need to measure the speed correctly, reach the requested value and still have room for the next curve or stop. We investigated those parts in the [OTOS tests](otos.md) and [localisation and driving tests](localisation-development.md).
