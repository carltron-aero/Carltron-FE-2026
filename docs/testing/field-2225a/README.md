# Field measurements

Run **2225a** connects physical actuator output to the timing in [the integration chapter](../international-integration.md#three-passes-and-a-first-attempt-park). The other data set here is the separate circle experiment used to choose the floor-sensor height.

From the repository root, run:

~~~sh
python docs/testing/field-2225a/check.py
~~~

Python 3 uses only its standard library. The check verifies the data and source files by SHA-256. It reads the command records directly and prints the following field results to their displayed precision.

| First authorised nonzero request to | Elapsed |
| --- | ---: |
| Lane-stop brake request | 37.70 s |
| Reverse entry | 37.91 s |
| Parked | 44.65 s |

Across 4,325 authorised ticks the oldest command was 41.4 ms old, leaving 18.6 ms before expiry. The complete command log contains zero expiry ticks. This is elapsed robot time. The first request preceded sustained measured motion by about 0.49 s.

## What ran on the car

The Pi ran the `architecture-parking-margin-20261121` field build at 100 Hz motion control. The motor used Drive/Brake with a target-model speed controller, a 40% configured limit and a 0.70 m/s route request. The estimator obtained its initial pose on board. The four virtual signs fixed the route geometry for the parking test, and the external cameras recorded the parked footprint independently and could veto motion.

| Source from the field build | What to inspect |
| --- | --- |
| [Motion process](source/motion_process.py#L28) | The publisher prepares the packet before committing the next shared slot. The motion process checks the deadline before driving the PWM outputs. |
| [Parking controller](source/competition_parking.py#L299) | The stationary check uses raw displacement and heading under continuous braking. The manoeuvre carries the resulting rest decision into the next leg. |

The [configuration and hashes](record.json) identify these two archived package members, the run archive, its manifest and the original command log. The modules are source references from this run. The [Pi installation guide](../../setup.md) covers the application in the main source tree. The [command export](commands.csv) retains every row and eight original fields. Times use the Pi monotonic clock in seconds. Command age is in milliseconds and duty is a fraction. The zero of the elapsed-time calculation is the first authorised nonzero speed request.

## Replaying the lane-stop hold

During the assisted drive b5c4d the velocity reading stayed above the rest threshold after braking. The [fixture](b5c4d-rest.json) retains the admitted OTOS poses and command tick times around that stop. The check runs the [field controller’s stationary-window function](source/competition_parking.py#L299) at each recorded tick. It first accepts at 0.270 s after the brake request. With 20 mm/s of drift along the recorded X axis added to the position series, or with five of every ten readings omitted, it holds for the entire 1.5 s comparison. This exercises the decision on recorded input. The car’s actual course after a hypothetical earlier release is unknown.

## Mounting height

Each row in the [window data](height-windows.csv) describes 200 ms on a 1.10 m clockwise circle. The ratio is native OTOS travel divided by optical travel. A severe window falls below 80% at all three tested time alignments. The calculator groups by measured optical speed, including the lower band edge and excluding the upper one. Compare the 26 completed laps at 20 mm with the 26 at 27 mm. The shorter 18 mm arm covers blocks 2 and 3. Compare it with the same blocks at 20 mm. [Experiment and interpretation](../localisation-development.md#choosing-the-floor-sensor-height)
