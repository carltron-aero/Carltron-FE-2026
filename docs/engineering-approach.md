# Engineering approach

[Engineering journal · Contents](../README.md#journal-contents)

We design for repeatable autonomous runs. That means being able to explain a missed turn, replace a damaged part between runs and tell whether the next revision actually helped. Four principles guide those decisions.

- **Put reliability first.** We judge a change over the full run. A faster straight is useful only if the car can still make the next passing decision and reach the bay under control.
- **Start with the requirements.** We use the course geometry, the required manoeuvres and the available space to decide what the car needs. We compare standard parts and custom designs against those needs.
- **Solve problems at their source.** We address the cause in the mechanics, electronics, sensing or software. We add parts or control logic only when the benefit justifies the extra complexity.
- **Measure the effect of each change.** We use bench tests, replay or simulation to isolate a change, then field runs to see how the car performs as a whole.

One early decision was where to put the sensors. We looked at which walls, signs and bay dividers a single scan plane could see before settling the axle, battery and board positions. Later, when the car stopped short of its target speed, we repeated the same requests with charged packs before changing the controller. In each case, a specific observation guided the next decision. [Sensor layout](mobility.md#laying-out-the-sensors-and-chassis) · [Matched pack test](hardware.md#pack-voltage-and-drive-response)

| What we demonstrated | How we checked it |
| --- | --- |
| **103 of 105 live-sign Obstacle drives completed three laps and parked.** | The car found physical signs, identified their colours and chose its passing sides on board. This campaign used the original motor and perpendicular parking. The two timeouts informed our localisation recovery changes. [Field campaign](testing/german-final.md) |
| **112 of 119 parallel-parking trials finished inside the bay with the current motor.** | Each trial ran the approach and parking manoeuvre on the mat. We checked the stopped footprint and used the results to refine braking and the reverse entry. [Parking campaign](testing/parallel-parking.md#recorded-bay-test-outcomes) |
| **The packaged planner makes the same inside-lane decision for a recorded red sign.** | We give the planner the slot and colour the car committed during the physical pass. It returns the same gate and lane recorded on the field. [Recorded pass and check](testing/obstacle-decision.md#checking-the-same-decision-in-the-release) |
| **The moving car made three correct passes and parked after a delayed virtual red observation.** | We changed the camera reveal distance while leaving the LiDAR trigger fixed. MATLAB traced the planner's camera votes and scored each pass from Optical Motion Tracking. [Moving Matrix experiment](../models/simulink/full-mission/field-test/PILLAR-MATRIX.md#moving-car-with-a-virtual-pillar) |

[Continue in the journal · 1. Chassis, drivetrain and steering](../README.md#1-chassis-drivetrain-and-steering)
