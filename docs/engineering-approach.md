# Engineering approach

[Engineering journal · Contents](../README.md#journal-contents)

We design for repeatable autonomous runs. That means being able to explain a missed turn, replace a damaged part between runs and tell whether the next revision actually helped. Four principles guide those decisions.

- **Put reliability first.** We judge a change over the full run. A faster straight is useful only if the car can still make the next passing decision and reach the bay under control.
- **Start with the requirements.** We use the course geometry, the required manoeuvres and the available space to decide what the car needs. We compare standard parts and custom designs against those needs.
- **Solve problems at their source.** We address the cause in the mechanics, electronics, sensing or software. We add parts or control logic only when the benefit justifies the extra complexity.
- **Measure the effect of each change.** We use bench tests, replay or simulation to isolate a change, then field runs to see how the car performs as a whole.

One early decision was where to put the sensors. We looked at which walls, signs and bay dividers a single scan plane could see before settling the axle, battery and board positions. Later, when the car stopped short of its target speed, we repeated the same requests with charged packs before changing the controller. In each case, a specific observation guided the next decision. [Sensor layout](mobility.md#laying-out-the-sensors-and-chassis) · [Matched pack test](hardware.md#pack-voltage-and-drive-response)

| Engineering area | What we measured or checked |
| --- | --- |
| Drive and steering | The current drivetrain sustained **2.19 m/s** on two measured circle laps and can creep at about **0.15 m/s** for parking. The assembled car has about 3 mm of rolling free play with the ball differential. [Gearing and drive tests](mobility.md#choosing-the-gear-ratio) · [Differential](mobility.md#limited-slip-ball-differential) |
| Power and sensing | Repeating the same speed requests with charged packs reduced median speed error from **0.085 to 0.019 m/s**. We size the logic and steering supplies separately so steering transients stay off the Pi's regulator. [Battery comparison](hardware.md#pack-voltage-and-drive-response) · [Supply design and wiring](hardware.md#custom-main-board) |
| Autonomous driving | **103 of 105** live-sign runs completed three laps and parked. International Final Surprise Rule qualification added **32 three-lap finishes with parking across 11 layouts**. [Main validation](testing/german-final.md#validation-runs) · [Surprise Rule qualification](testing/international-integration.md#surprise-rule-field-qualification) |
| Integration and recovery | The main-campaign timeouts exposed a localisation hold that could end before a fresh wall fit. In the later Surprise Rule tests, four runs recovered from a LiDAR hard brake during departure and finished. The same qualification build also provided **34,031** timed motor updates. [Localisation diagnosis](testing/german-final.md#otos-contamination) · [Control timing](testing/b53/#decision-and-motor-timing) |
| Build and verification | One guide links the tested application, installation, calibration and field cards. Its desktop check reproduces the run counts and passing-side decisions from the retained data. [Build files and reproduction](../REPRODUCE.md) |

For the moving Matrix test, we changed the camera reveal distance while keeping the LiDAR trigger fixed. MATLAB traced the planner's camera votes and Optical Motion Tracking measured three correct-side passes before the car parked. [Moving Matrix experiment](../models/simulink/full-mission/field-test/PILLAR-MATRIX.md#moving-car-with-a-virtual-pillar)

[Continue in the journal · 1. Chassis, drivetrain and steering](../README.md#1-chassis-drivetrain-and-steering)
