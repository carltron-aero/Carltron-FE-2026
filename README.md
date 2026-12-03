# Team Carltron · Future Engineers 2026

![Team Carltron’s car with its international bodywork and front light illuminated](v-photos/international-front.jpg)

We are Team Carltron from Germany. For WRO Future Engineers 2026 we built a rear-wheel-drive car to carry speed through corners and still place its whole footprint inside a parking bay. We designed the chassis, steering linkage and ball differential together so we could choose the gearing and turning geometry for both.

Our Raspberry Pi 5 builds a map as the car drives. A 360° LiDAR scanner measures the direction and distance to walls and possible traffic signs. For a sign, the Pi checks its colour in the corresponding part of an upward-facing fisheye camera image. A sensor looking down at the mat measures how the car moves between scans. With its position and the passing sides on the same map, the car can plan through the next corner. Pure Pursuit turns that plan into steering by aiming at a point ahead on the curve.

In our main Obstacle validation campaign, **103 of 105 runs completed three laps and parked** after finding physical signs and choosing passing sides on board. For the International Final, we developed parallel parking and tested the Surprise Rule, which can change a sign's height and visible colour. The Surprise Rule campaign recorded **32 three-lap finishes with parking across 11 layouts**. All 15 checked decisions at modified signs in the fixed-build block matched the required passing side. In the Open development campaign, we completed **all 64 planned placements** across six barrier arrangements. [Obstacle validation](#6-open-and-obstacle-validation) · [Surprise Rule qualification](#surprise-rule-field-qualification) · [Open qualification](#open-field-qualification)

**Candidate 55 is our current combined build for the Open and Obstacle Challenges.** In Obstacle field tests, its short-sign position check resolved a conflict. The car completed three laps and parallel-parked with the bay dividers in place, clockwise on Layout 03 and counterclockwise on Layout 11. We checked the passing sides in the field footage. [Candidate 55 downloads and field results](RELEASE.md)

Shadows and late LiDAR detections can affect when the car chooses a passing side. Our test setup, *the Matrix*, injects simulated sensor readings into the car’s perception system in real time during repeatable drives on the real mat. A virtual green sign moved the car onto the outside line while the empty gate kept it on the inside. With a real green sign, the car took the same outside line and met three preset tolerances on the first approach. We also compared two passing policies in closed-loop Simulink. [MathWorks Modeling Award entry](#9-matlab-and-simulink) · [Download the MATLAB project](models/simulink/Carltron-Matrix-MATLAB-Project.zip)

To find out where the car actually went, we built Optical Motion Tracking. Two field cameras measure its motion independently, so we can distinguish a position error from a steering error. To choose what to drive next, we developed the FE Test Suite. It records which layouts and starts we have tried and identifies corner transitions we still need to exercise. Any team can use it in the browser. [Use the FE Test Suite](https://carltron-aero.github.io/fe-test-suite/)

[Vehicle and CAD](#1-chassis-drivetrain-and-steering) · [Power and wiring](#2-power-distribution-and-sensor-installation) · [Route planning](#4-route-planning-and-steering) · [Field validation](#6-open-and-obstacle-validation) · [Rebuild the car](docs/operations/rebuild-and-acceptance.md) · [Reproduce the results](REPRODUCE.md)

[Download the PDF version of this documentation](docs/Carltron-Engineering-Journal-2026.pdf) · [Vehicle bill of materials](#vehicle-bill-of-materials) · [Challenge videos](#challenge-videos) · [Download Candidate 55](docs/testing/b53/candidate-55.tgz)

> **Documentation status · International Final edition 1.4**
>
> This is the edition of our engineering journal for judging at the 2026 WRO International Final. Last updated on 3 December 2026 at 04:37 CET. We may add clarifications and supporting material over the coming days.

> **What’s new since the main submission**
>
> - **Surprise Rule.** The field record covers 11 layouts and links to the Candidate 53 qualification package. In the planned eight-layout campaign, we completed all 16 layout-and-direction combinations, one on a retry. The onboard reconstruction shows **288 of 288 sign crossings on the required side**. [Field qualification](#surprise-rule-field-qualification)
> - **Obstacle software.** Across both Candidate 55 field repeats with the bay dividers installed, the logged axle paths show **42 of 42 sign crossings on the required side**. [Field results](docs/testing/field-evidence/#candidate-55-video-review) · [Verify the 42 sign crossings](docs/testing/field-evidence/candidate55/)
> - **MathWorks.** Three controlled Matrix drives through an empty gate and a real-sign check against a saved Simulink prediction. [Layout 08 results](#would-a-real-sign-produce-the-same-result) · [Check Layout 08 in MATLAB](models/simulink/REPRODUCE.md#check-the-layout-08-controls-and-physical-sign)
> - **Rebuild.** Assembly, setup and first-drive checks in one guide, with fitting and separate check captures for the two depth modules and the fisheye camera. [Rebuild and acceptance](docs/operations/rebuild-and-acceptance.md)

<!-- journal -->

## Journal contents

| Chapter | Inside the chapter |
| --- | --- |
| [Engineering approach](#engineering-approach) | The principles we use to make design decisions and test them on the car. |
| [1. Chassis, drivetrain and steering](#1-chassis-drivetrain-and-steering) | Why we built an adjustable limited-slip ball differential and how we tested the drivetrain, gearing and steering. |
| [2. Power distribution and sensor installation](#2-power-distribution-and-sensor-installation) | Power budgets, mainboard construction and the alignment of the LiDAR, camera and floor sensor. |
| [3. Onboard software and localisation](#3-onboard-software-and-localisation) | How pose, route and command authority are separated, from sensor readings to motor output. |
| [4. Route planning and steering](#4-route-planning-and-steering) | How Open wall observations and Obstacle signs determine the line, how the corner editor shapes it, and how Pure Pursuit follows it. |
| [5. Optical Motion Tracking](#5-optical-motion-tracking) | Measuring the rear-axle trajectory with two cameras and checking the spatial and timing errors. |
| [6. Open and Obstacle validation](#6-open-and-obstacle-validation) | Timing 103 parked finishes, diagnosing the two timeouts and measuring which layouts we covered. |
| [7. Localisation at driving speed](#7-localisation-at-driving-speed) | Separating steering error from odometry drift on physically measured laps. |
| [8. Parallel parking](#8-parallel-parking) | Working back from the bay to a staging pose, then measuring the clearance of the whole car. |
| [9. MATLAB and Simulink](#9-matlab-and-simulink) | Changing the route with simulated sensor data, checking it with a real sign and comparing passing policies in Simulink. |
| [10. International course integration](#10-international-course-integration) | Following a physical drive from departure to parallel parking, with the command deadline and two camera measurements of the finish. |
| [11. Chassis assembly](#11-chassis-assembly) | Installing the axles, steering, sensor tower and mainboard, then checking them on the bench. |
| [12. Software installation and startup](#12-software-installation-and-startup) | Preparing the Pi, testing the sensors and reproducing the application configuration of a recorded run. |
| [Vehicle bill of materials](#vehicle-bill-of-materials) | The fitted parts and quantities, with links to fabrication files and the mainboard parts list. |
| [Appendix A. Annotated control source](#appendix-a-annotated-control-source) | Fifteen source listings for six control decisions, from the beam timestamps to a protective stop. |

For the five engineering criteria, follow [mobility and mechanical design](#1-chassis-drivetrain-and-steering), [power and sensor architecture](#2-power-distribution-and-sensor-installation), [software and obstacle strategy](#4-route-planning-and-steering), [systems decisions on the field](#three-passes-and-a-first-attempt-park) and [reproducing the build and measurements](#12-software-installation-and-startup).

**Build and test files** · [Vehicle bill of materials](#vehicle-bill-of-materials) · [Source code guide](src/) · [Mechanical models](models/) · [Mainboard files](schemes/) · [Experimental records](docs/testing/README.md)

**Photographs** · [Vehicle photographs](v-photos/) · [Team photograph](t-photos/)

### Challenge videos

| Open Challenge | Obstacle Challenge |
| --- | --- |
| [![Open Challenge robot on the field with its LiDAR map](video/open-challenge.jpg)](https://youtu.be/3aPxtPi-_KY) | [![Obstacle Challenge robot driving past traffic signs with its route map](video/obstacle-challenge.jpg)](https://youtu.be/hKOoEAfaaLw) |
| [Watch the Open Challenge on YouTube](https://youtu.be/3aPxtPi-_KY) | [Watch the Obstacle Challenge on YouTube](https://youtu.be/hKOoEAfaaLw) |

The Open walkthrough uses LiDAR wall observations to explain lane choice and the three-lap stop. The Obstacle walkthrough connects the sign measurements to the route through the gates and the reverse entry into the bay.

[Open film walkthrough](video/#open-film-and-wall-evidence) · [Obstacle film walkthrough](video/#obstacle-film-and-sensor-evidence) · [Filmed layouts and run settings](docs/testing/field-recipes/)

## Engineering approach

We design for repeatable autonomous runs. That means being able to explain a missed turn, replace a damaged part between runs and tell whether the next revision actually helped. Four principles guide those decisions.

- **Put reliability first.** We judge a change over the full run. A faster straight is useful only if the car can still make the next passing decision and reach the bay under control.
- **Start with the requirements.** We use the course geometry, the required manoeuvres and the available space to decide what the car needs. We compare standard parts and custom designs against those needs.
- **Solve problems at their source.** We address the cause in the mechanics, electronics, sensing or software. We add parts or control logic only when the benefit justifies the extra complexity.
- **Measure the effect of each change.** We use bench tests, replay or simulation to isolate a change, then field runs to see how the car performs as a whole.

One early decision was where to put the sensors. We looked at which walls, signs and bay dividers a single scan plane could see before settling the axle, battery and board positions. Later, when the car stopped short of its target speed, we repeated the same requests with charged packs before changing the controller. In each case, a specific observation guided the next decision. [Sensor layout](#laying-out-the-sensors-and-chassis) · [Matched pack test](#pack-voltage-and-drive-response)

| Engineering area | What we measured or checked |
| --- | --- |
| Drive and steering | The current drivetrain sustained **2.19 m/s** on two measured circle laps and can creep at about **0.15 m/s** for parking. The assembled car has about 3 mm of rolling free play with the ball differential. [Gearing and drive tests](#choosing-the-gear-ratio) · [Differential](#limited-slip-ball-differential) |
| Power and sensing | Repeating the same speed requests with charged packs reduced median speed error from **0.085 to 0.019 m/s**. We size the logic and steering supplies separately so steering transients stay off the Pi's regulator. [Battery comparison](#pack-voltage-and-drive-response) · [Supply design and wiring](#custom-main-board) |
| Autonomous driving | **103 of 105** live-sign runs completed three laps and parked. International Final Surprise Rule qualification added **32 three-lap finishes with parking across 11 layouts**. [Main validation](#validation-runs) · [Surprise Rule qualification](#surprise-rule-field-qualification) |
| Integration and recovery | The main-campaign timeouts exposed a localisation hold that could end before a fresh wall fit. In the later Surprise Rule tests, four runs recovered from a LiDAR hard brake during departure and finished. The same qualification build also provided **34,031** timed motor updates. [Localisation diagnosis](#otos-contamination) · [Control timing](docs/testing/b53/#decision-and-motor-timing) |
| Build and verification | One guide links the tested application, installation, calibration and field cards. Its desktop check reproduces the run counts and passing-side decisions from the retained data. [Build files and reproduction](REPRODUCE.md) |

For the moving Matrix test, we changed the camera reveal distance while keeping the LiDAR trigger fixed. MATLAB traced the planner's camera votes and Optical Motion Tracking measured three correct-side passes before the car parked. [Moving Matrix experiment](models/simulink/full-mission/field-test/PILLAR-MATRIX.md#moving-car-with-a-virtual-pillar)

## 1. Chassis, drivetrain and steering

### Laying out the sensors and chassis

Before we chose where to put the wheels and batteries, we looked at what the car would need to see. The walls, standard traffic signs and parking barriers stand upright on the mat. If we measure their faces at a height they all reach, we get the same top-down positions we would get by measuring at their bases. That let us use one 360° LiDAR scanner to measure ranges in a plane parallel to the mat. We mounted it low enough to intersect all three features. The side and rear views matter when the car is turning or leaving the bay, because the walls it uses to locate itself can be beside the car.

The LiDAR tells us where to look for a sign. Its colour tells us which side to pass. A forward-facing camera would lose sight of the sign as it moved alongside us. Mounting a wider-angle camera next to the scanner would keep more signs in view, but the two sensors would see a nearby sign at different bearings. The closer the sign, the more that offset would matter. We put an upward-facing fisheye camera directly over the LiDAR’s rotation axis so both sensors look from the same point in plan view. The lens is wide enough to see outward around the car even though it faces up. Those horizontal directions appear around a ring in the image. After aligning the sensors’ zero angles, we can take a bearing from the LiDAR and examine just that patch of the ring for colour.

![Orthographic vehicle side elevation showing the scanner and camera on a common axis, the rear shark fin and a full-height traffic sign on the same mat datum](docs/figures/coaxial-sensing-concept.svg)

*Side elevation projected from the STEP assembly. The tyres and the 50 × 100 mm sign share the mat line and scale. The inset shows the straight ribbon run through the centre gap in the shark fin, with a face view to show the flat cable profile. [Vehicle CAD](models/#complete-competition-vehicle) · [Sign dimensions](https://wro-association.org/wp-content/uploads/WRO-2026-Future-Engineers-Self-Driving-Cars-General-Rules.pdf#page=28)*

Stacking the sensors put the camera above the scan plane and the Raspberry Pi below it, so the camera ribbon has to cross that plane somewhere. We integrated a narrow rear extension into the LiDAR surround and call that extension the shark fin. The ribbon passes through the fin on its way down from the camera to the Pi. Keeping the crossing narrow and placing it directly behind the scanner confines the blocked LiDAR sightlines to the rear. The software accounts for that blind sector when deciding whether a previously mapped sign is still present. [Sensor selection and alignment](#seeing-the-field)

| Shark fin on the assembled car | Fisheye lens with the cover removed |
| --- | --- |
| ![Side photograph with the shark fin labelled between the camera housing and the electronics deck](v-photos/detail-right.jpg) | ![The uncovered fisheye lens and exposed ribbon mounted above the LiDAR](docs/figures/concentric-sensors.jpg) |

*The side view shows the shark fin in profile. In the close-up, the orange ribbon exits the camera board behind the lens. The fin guides it down to the electronics.*

A scan of a straight wall tells us how far the car is from the wall and how it is angled. It gives little information about forward travel along that wall, because the distance and angle can stay the same while the car moves. We need a way to measure that forward travel, so we added a downward-facing optical tracking odometry sensor, or OTOS. It tracks the texture of the mat between LiDAR sweeps. To do that it needs a clear opening in the chassis and a repeatable height above the floor. [Floor-sensor mounting and tests](#measuring-motion)

Those sensor positions shaped the base. The scanner sits low over the front axle, where both front wheels and the steering rods still need room at full lock. The OTOS window looks through the chassis beside that axle. A stock chassis would give us fixed wheel and battery positions and leave us to fit both mounts around them. We designed the base, tower, wheel mounts and battery carrier together in Onshape, a browser-based CAD tool that lets us share and version the same assembly. The CAD assembly lets us move the steering through its full travel and check each mount for interference before printing. We print the mounts separately so we can change a sensor position without replacing the chassis. [Chassis CAD and steering detail](models/#main-chassis)

### Rear-wheel drive

The car has to accelerate along the straights, steer around signs and turn into or out of the bay at low speed. A smaller turning circle gives us more room to line up with the bay. We used a turning diameter below 45 cm as an early design target while choosing the wheelbase and linkage. For the parking controller we need two separate quantities. The rear-axle radius describes the path we command. The swept body tells us whether the bumper and wheels have room to follow it.

We considered four-wheel drive for traction and rear steering for a tighter turn. Driving the front wheels would put drive hardware into the steered axle beneath the sensor tower. Steering the rear wheels would add a second linkage near the drivetrain and battery carrier. Our CAD comparisons and early prototypes led us to use one motor at the rear and one steering servo at the front. That left the front axle clear for the steering travel and the two sensor mounts.

#### Limited-slip ball differential

The outside rear wheel travels farther than the inside wheel in a corner. With a rigid axle, one or both tyres would scrub across the mat. We had previously used a conventional geared differential to let the wheels turn at different speeds. Its internal gears took up space and added backlash at each mesh. That play matters when the car changes from forward to reverse during parking, because some driveline movement is absorbed before torque reaches the wheels. We designed a compact **limited-slip ball differential** by building the differential into the final-drive gear itself.

The motor pinion drives the centre gear, which carries twelve steel balls. Two clutch plates press against the balls, one on each side, and each plate drives its own axle half. The two friction interfaces form a double-sided clutch. On a straight, they transmit torque to both wheels. In a turn, the balls roll between the plates, allowing the outer wheel to speed up and the inner wheel to slow by a corresponding amount. While both contacts roll, the centre gear turns at the average speed of the two axle halves, just as it does in a conventional differential. [Ball-seat geometry and rear assembly](models/#drivetrain-gears)

The clutch preload is the force that presses the plates against the balls. Higher preload couples the two axle halves more strongly when one rear tyre loses grip. Lower preload lets the wheels turn at different speeds more freely in a tight corner. We increased the coupling after observing wheelspin on a clockwise bay departure. Steering angle and launch effort also changed in that session, so the departure results reflect those changes together.

The preloaded contacts remove the internal gear clearances of the earlier differential. When we rock the assembled car forward and backward, we measure about **3 mm of rolling free play** before the drivetrain takes up torque. That bench check includes the motor gearbox and the external pinion-to-differential mesh.

| Ball differential with one plate removed | Rear drivetrain with the current motor |
| --- | --- |
| ![Steel balls seated in the purple centre gear with one drive plate removed](docs/figures/ball-differential.jpg) | ![Rear motor and limited-slip ball differential installed in the chassis](docs/figures/rear-drivetrain-november.jpg) |

*Removing one clutch plate exposes the ball seats. The installed view shows the Pololu motor driving the differential through the pinion.*

The first straight teeth engaged unevenly and we observed vibration. Angling the teeth lets the next contact begin before the previous one releases. A single helix also pushes along its shaft, so we mirrored the tooth angles across the gear width to oppose that thrust. For the pinion and centre gear we chose carbon-fibre-reinforced PETG (PETG-CF) over the PLA used for many other printed parts. The tooth flanks have to retain their shape through repeated loaded contact. The print models show the double-helical teeth and the 19.45 mm spacing between the shafts. [Gear exports and CAD sections](models/#drivetrain-gears)

In drivetrain endurance checks we recorded less than a 2% increase in drivetrain play after a reported test distance of more than 12 km. We retained the 21:60 gear pair through the motor change. Our inspection found no visible tooth-flank damage and no measurable change attributable to wear in the bench check.

Across the car's development, we recovered **about 18.1 km of driving from 2,096 individual drives**. That count includes 1,115 separately commanded calibration legs. A complete challenge attempt counts once, including parking. The archive total records use of the car across development builds. [Drive counts, distance estimates and coverage](docs/testing/drivetrain.md#recorded-driving-distance)

| Tooth flanks | Complete rear drive on the bench |
| --- | --- |
| ![Close-up of the PETG-CF pinion and differential gear showing their double-helical tooth flanks](docs/figures/gear-teeth-november.jpg) | ![Rear drive module with both wheels, the Pololu motor, pinion and differential assembled](docs/figures/rear-drive-module-november.jpg) |

*Gear-pair inspection after the motor change. The close-up shows both halves of the double helix. The wider view shows the mesh between the motor and the right-hand wheel in the photograph.*

### Choosing the gear ratio

The gearing has to work at both ends of a run. We targeted **2.0 m/s** where the car has room to accelerate and a controllable 0.15 m/s for parking, where it has to reverse and settle at a precise position. A larger reduction gives the rear axle more torque for a given motor torque, but the motor then has to turn faster to reach the same road speed. We kept the 21-tooth pinion and 60-tooth differential gear when we fitted the Pololu 25D HP gearmotor. That gave us a **2.86:1 reduction** to assess against both targets.

| Configuration | Motor | Pinion → differential | Measured high-speed reference |
| --- | --- | ---: | --- |
| Regional build | 25GA-371 | 15 → 66 | ≈0.62 m/s, regional test |
| Original motor with final gears | 25GA-371 | 21 → 60 | 0.94 m/s, straight full-charge duty sweep |
| International Final build | Pololu 25D HP | 21 → 60 | 2.19 m/s, two sustained laps on a 1.10 m-radius circle |

At the same pinion speed, the 21:60 pair turns the wheels 54% faster than the regional 15:66 pair, with 35% less ideal torque multiplication. Using the nominal 43.2 mm tyre diameter, 2.0 m/s calls for about 2,530 rpm at the motor gearbox output with the 21:60 pair, compared with about 3,890 rpm with the old ratio. The duty sweep with the original motor established the baseline for this gear pair. The current motor reached our high-speed target with the same pair, and the low-speed tests below established usable parking effort without changing the gears again. [Previous motor calibration](docs/testing/REPRODUCING.md#original-motor-duty-sweep) · [Current motor measurements](docs/testing/drivetrain.md#sustained-speed-on-a-curve)

#### Speed control with the current motor

The earlier controller found a starting duty for a desired speed from a measured lookup table. Duty is the fraction of each switching cycle spent driving the motor. That table called for about 59.4% at a 0.10 m/s request with the 25GA-371. When we carried that table over to the Pololu, a 0.38 m/s request produced a 73.4% starting command. Even after feedback subtracted its full eight percentage points, OTOS measured a peak of 0.94 m/s. Reusing the table would have given the planner a very different braking distance. [Commissioning trace](docs/testing/drivetrain.md#competition-speed-feedforward)

We fitted the current motor's forward response using applied duty and OTOS speed from 124 rolling segments in 27 campaigns. On six held-out campaigns, the 95th-percentile prediction error 240 ms ahead fell from 0.201 m/s with a constant-speed forecast to 0.076 m/s with the selected linear model. The model predicts how the car's speed changes for a given motor duty. The controller solves that relationship in reverse, using the requested speed and acceleration to work out the duty to apply before checking the measured speed. This initial command is the feedforward duty. For example, it starts from 37.7% at a steady 0.70 m/s and 45.7% if the request is increasing at 1.0 m/s², before applying speed feedback and the duty ceiling. [Fit and archived controller](docs/testing/drivetrain.md#competition-speed-feedforward)

In Drive/Brake mode the motor bridge drives during the commanded fraction of the cycle and brakes for the remainder. This gives the controller a way to slow the car on each cycle. It can also select coasting for small overspeed corrections. An expired command calls for braking. The forward fit is for rolling motion. Parking has separate calibration for breaking away from rest, keeping the car rolling in reverse and stopping the final turn. [Bridge output states](src/competition/src/prod/robot_core/hw_pwm.py#L422-L454) · [Speed control](src/competition/src/prod/robot_core/drivebase.py#L1455-L1492)

![Current motor calibration showing reverse rolling speeds at fixed effort and forward feedforward at two requested accelerations](docs/figures/international-drive-calibration.svg)

*Left, reverse position slopes measured optically on the reverse bench trials. The 9% points reached the leg's distance limit before the four-second hold was over. Right, the forward equation's output before feedback and limits. The 40% line marks the cap in the west-bay timing field comparison.*

#### Low-speed control and parking

The previous motor could drive at about 0.10 m/s. We set the current car's parking target at 0.15 m/s and tested what effort actually kept it moving. After a short powered launch, 7% reverse Drive/Brake effort let it stall and 8% gave mixed results. At 9%, Optical Motion Tracking measured **0.147 and 0.156 m/s** in two reverse legs. In a separate straight-line hold test, 46.2% Drive/Coast briefly gave 0.15 m/s and then stopped. At 46.6%, the car was still moving at 0.150 m/s late in the four-second hold. The difference is why we calibrate from sustained movement and keep the two switching modes separate. [Low-duty trials](docs/testing/drivetrain.md#low-speed-validation-with-the-current-motor)

We also measured how long parking takes to get moving. For each leg the controller first supplies enough effort to start, then changes to the rolling setting once it observes displacement and sustained speed. In three reverse-entry trials per setting on the current motor, calibrated launch shortened the time to confirmed movement from **1.03–1.25 s to 0.09–0.11 s**. In a clockwise rehearsal repeat with freshly charged packs, reverse entry moved 5 mm in 0.17 s and the car parked 5.66 s after the lane stop. Its moving reverse-entry median was 0.121 m/s at a 0.15 m/s request. The same profile's earlier run needed retries and took 14.70 s from the lane stop. The repeat also followed a Pi reboot and we had no loaded voltage measurement. [Launch tests](#launching-the-parking-legs) · [Charged-pack comparison](docs/testing/drivetrain.md#low-speed-validation-with-the-current-motor)

Across 119 driven bay-test cycles with the current motor, **112 finished within the defined bay footprint** under the recorded containment check. Seven began but ended before a scored finish. These development runs covered several controller revisions, including bays with boundaries represented in software. [Parking outcomes and scoring](#recorded-bay-test-outcomes)

#### Sustained speed with the current motor

We used a 1.10 m-radius circle to check the 2.0 m/s target under sustained load. The fastest two completed laps measured **2.195 and 2.193 m/s** with Optical Motion Tracking, at about 99% median applied duty. On the tighter field we limit speed according to the route and controller settings. Two west-bay timing runs used a 40% duty ceiling and returned median onboard speeds of 0.645 and 0.639 m/s at a 0.90 m/s request. The clockwise rehearsal charged-pack demo used a 1.40 m/s route ceiling on a virtual sign layout. Onboard medians reached 1.29 and 1.23 m/s on laps two and three, after the first-lap observation stops. [Circle measurements](docs/testing/drivetrain.md#sustained-speed-on-a-curve) · [Field results](docs/testing/drivetrain.md#competition-speed-feedforward)

![Requested speed, ground speed from Camera 2 and applied motor duty on the circle test](docs/figures/circle-v100-speed.svg)

*The vertical lines separate the four measurement laps. The subsequent finishing lap stopped about 2.71 m before the home point and is outside the sustained-speed comparison.*

### Front steering

At speed, the front wheels need to make small corrections promptly. At parking speed, they need enough lock to turn the car in the space available. Our earlier off-the-shelf steering assembly and larger servo took up space where we wanted the sensor tower, and the servo fell short of the speed and precision we wanted. We designed the knuckles, linkage and mounts together so we could check the full sweep below the scanner and keep the scanner low.

#### Steering servo

The servo has to reach large wheel angles through a short linkage, with enough torque to move the tyres when the car is barely rolling. Our linkage uses about 75° of servo rotation from centre to full lock. We chose the compact **KST MR320 V2.0, 180° version** for the combination of travel, speed and torque. Its steel gears transmit the load and its magnetic position sensor measures the output angle without a sliding contact. The servo runs on our 8.4 V accessory rail. At the published 7.4 V speed rating, 75° takes about 0.10 s before allowing for tyre load and controller response.

| Servo | Torque at 7.4 V | Time per 60° at 7.4 V | Published travel |
| --- | ---: | ---: | --- |
| **KST MR320 V2.0, installed** | 5.5 kgf·cm | 0.080 s | ±90° at 1,000–2,000 µs |
| KST DS215MG V8.0 | 3.7 kgf·cm | 0.055 s | ±70° by default |
| KST X08H Plus V6.0 | 4.84 kgf·cm | 0.120 s | ±60° at 1,000–2,000 µs |

The catalogue comparison shows the trade-off at a common voltage. The DS215MG has the faster rating but less torque and less default travel than the MR320. The thin X08H would save space, but its published travel over the standard pulse range is shorter than the linkage uses. [MR320 specification](https://www.kst-servo-shop.de/KST-MR320-V2.0-1800-5.5kg.cmat7.4V/KST-1303) · [DS215MG datasheet](https://www.flyingtech.co.uk/wp-content/uploads/2025/06/DS215MG_V8.0Technical_Specifcation.pdf) · [X08H datasheet](https://www.kst-servo-shop.de/media/fe/ab/ed/1742553022/KST_0012_X08H_Plus_V6_X08_Plus_V6_DB_21_08_2024_de.pdf)

#### Knuckles and tie rod

In a corner the inside front wheel follows a smaller circle than the outside wheel. To roll along its own circle without scrubbing sideways, the inside wheel has to turn farther. We used **positive Ackermann geometry** as the target. In an ideal low-speed turn, a line through each front wheel centre perpendicular to its rolling direction meets the extended rear axle at one point. That is the instantaneous centre of the turn. The midpoint of the rear axle is 104 mm behind the front axle and is the reference point we use to describe the car's motion.

The servo horn moves one steering knuckle, the pivoting part that carries the wheel, through a threaded ball-joint link. Adjusting that link sets straight ahead. The transverse tie rod couples the two knuckles. Its pivots sit 14 mm behind the kingpin line and slightly inboard of the kingpins, so the rod spans 88.13 mm between pivots across a 92 mm kingpin spacing. As the driven knuckle rotates, the fixed-length tie rod pulls or pushes the opposite steering arm through a different angle. We swept the assembly in CAD to check that both steering links and tyres clear the tower at full lock.

![Front steering assembly viewed from behind, with the servo horn, threaded link and knuckle visible](docs/figures/front-steering-assembly.jpg)

*Front axle viewed from behind with the tower removed. The threaded link connects the servo horn to the steering arm. The CAD view below shows how the transverse tie rod connects the two knuckles.*

![Steering geometry showing the ideal turn centre on the rear axle and an underside CAD projection of both steering knuckles and the tie rod](docs/figures/steering-kinematics.svg)

*The left view shows the Ackermann target. The right view projects the two knuckles and tie rod directly from the vehicle STEP in the neutral position. [Chassis and steering CAD](models/#front-steering-parts) · [Linkage calculation](models/#linkage-geometry)*

In the rigid-link calculation, wheel B reaches +32.9° when wheel A is at +30°. With A at −30°, B reaches −27.6°. The inside wheel therefore turns farther in both directions. The calculation isolates the linkage geometry. The servo link, joint play and tyre deformation affect the turn the real car makes on the mat.

#### Turning on the mat

For path following, we describe the turn using the midpoint of the rear axle and one equivalent steerable wheel on the front centreline. The linkage supplies the different angles at the two actual front wheels. The steering command runs from −1 to +1, with the signs selecting opposite directions. Reverse tests on the mat gave rear-axle radii of 107.9 mm at −0.80 and 109.6 mm at +0.80, equivalent to circles about 216 and 219 mm across at the axle. The car settled slightly away from these calculated arcs. Modelling that endpoint offset improved the forecast more than adjusting the radius alone. [Measured arcs and forecasts](models/simulink/parking-arc/)

The earlier workshop estimate of about 42 cm referred to the whole car's turn and used an undocumented measurement reference. We use a defined body envelope for clearance. With the measured radii and the body outline used by the parking planner, a full constant-radius turn would sweep a circle about 45 cm across. For a particular parking leg we place the outline at each sampled axle pose and measure its distance to the bay boundaries. This captures the risk of a nose corner swinging over a divider even while the axle remains clear. [Body clearance in the bay](#comparing-onboard-and-optical-margins)

The wheel package has to leave the scan plane clear while putting enough rubber on the mat. We chose 43.2 × 14 mm tyres with about 0.6 mm of tread and drew our own rims around the hubs and bearings. The tyres are our only LEGO parts, supplied by the world-record holder for toy tyre production. [Guinness World Records](https://www.guinnessworldrecords.com/world-records/100909-largest-tyre-manufacture-per-annum)

### Bodywork

The bodywork has to protect the electronics from contact and help the Raspberry Pi sustain its processing rate. The Pi, converters and motor bridge release heat into a small space. When heat builds up around the Pi, it can reduce its clock speed just as the car needs timely perception and steering updates. We designed the shell and chassis together as an air duct. Air enters around the front wheel housings, passes over the Pi heatsink and power electronics, then the two rear fans draw it out through the underside.

With the fans running, we estimate one enclosure volume of air passes through the car about every **14 seconds**. The Pi reported no throttling after both west-bay timing runs, including one with additional vision and depth processing. We also used computational fluid dynamics to compare the flow around the shell and see where the sensor tower disturbed it. The streamlines below trace the external flow in that model.

![Simulated airflow around the robot's bodywork](docs/figures/bodywork-airflow.png)

*External streamlines from the bodywork flow simulation. The chassis fans exhaust the internal cooling flow through the rear underside.*

We put the status lights on the shell so we can see them from outside the field. The white front strip can also light nearby traffic signs. Between runs we need access to the boards without reaching for a cable connector. Guides align the shell, magnets hold it down and spring contacts close the lighting circuit as it seats.

![Spring-contact connector beside the steering servo on the front edge of the chassis](docs/figures/shell-light-contacts.jpg)

*The spring contacts meet as the shell seats on its guides.*

Under the scoring rules for the perpendicular-parking build, a car could earn full points in either orientation if its entire footprint finished inside the bay. We designed for a reverse entry that finished nose-out, perpendicular to the driving direction along the straight. The short shell was 192.31 mm long, leaving 7.69 mm of the nominal 200 mm bay depth before allowing for the rest of the car or any error in the final angle. Once lined up across the bay, we could reverse straight in and avoid a further steering transition between the barriers. [Short-shell drawing](models/#short-shell-for-perpendicular-parking)

The International Final awards full parking points for a contained, parallel finish. The body width now governs the cross-bay fit at the finish, while the front and rear corners can swing wide on the way in. We check the outline through the whole turn, including the approach to the markers. [International rules, Appendix A](https://wro-association.org/wp-content/uploads/WRO-2026-Future-Engineers-Self-Driving-Cars-General-Rules.pdf#page=41) · [Measured parking clearances](#comparing-onboard-and-optical-margins)

#### Replaceable nose and test fixture mounts

The front sensor package needs a repeatable position, but it also needs to come apart quickly when we change a mount. The chassis plate ties together the axles, battery carrier and electronics. Replacing it means rebuilding much of the car. We printed the sensor nose separately and added a locating pin that seats in the chassis plate. We can change a mount or replace a damaged nose while keeping the front axle and the main chassis assembled. In one complete teardown and rebuild, we took the complete car down to individual parts and reassembled it in about **90 minutes**, including pauses for photographs. [Nose assembly drawing](models/#complete-competition-vehicle)

![Printed chassis and separate sensor nose laid out on the bench](docs/figures/nose-and-chassis-joint.jpg)

*The separately printed nose sits at the front of the chassis base. [Close-up of the locating pin and its mating feature](docs/figures/nose-locating-pin.jpg)*

The chassis also has a front and rear mounting system for experimental setups. Mechanical features locate each attachment and magnets retain it. At the front we swapped fixtures for the floor-facing OTOS to vary its height above the mat without rebuilding the chassis. That let us compare how sensor height affected the reported distance on the same car. At the rear the guides locate a removable Optical Motion Tracking marker carrier. The cameras use its known offset to recover the rear-axle position. The carrier detaches with the rear drivetrain in place. [Floor-sensor height measurements](#choosing-the-floor-sensor-height) · [Marker geometry](#field-geometry-and-markers)

![Annotated front height fixture and rear magnetic mounting points with the motor, differential and wheels installed](docs/figures/experimental-fixture-mounts.jpg)

*The front fixture sets the height of the floor sensor. At the rear, the marker carrier seats at the two magnetic guides. [Marker carrier fitted to the car](docs/figures/rear-tracking-marker-mount.jpg)*

## 2. Power distribution and sensor installation

On a straight, the LiDAR tells us how far the car is from the side walls. That distance changes little as the car drives parallel to a wall, so a downward-facing Optical Tracking Odometry Sensor (OTOS) measures travel by tracking the texture of the mat. The LiDAR also gives us the direction to a traffic sign, called its bearing. The camera checks the colour in that part of its image. We chose a Raspberry Pi 5 with 8 GB of memory to process those streams, retain timestamped images and command the steering and drive through its hardware interfaces. The electronics have to keep doing that work while the motor accelerates, the steering changes direction and the car slows for parking. Those simultaneous loads shaped the power system.

### Power distribution

#### Sizing the supply

The car can accelerate and turn at the same time. The drive motor and servo then call for more current while the Pi and sensors still need a stable supply. We sized the supply for those short bursts and the batteries for an hour between changes in a test session. For the original motor and sensor set we combined component specifications and bench observations into the peak budget below, including estimated conversion losses.

| Load | Peak power allowance |
| --- | ---: |
| Original 25GA-371 drive motor | 14 W |
| Steering servo | 11 W |
| Raspberry Pi 5 | 15 W |
| RPLIDAR S3 | 4 W |
| Other sensors, camera, lighting and I/O | 4 W |
| **Total: 14 + 11 + 15 + 4 + 4** | **48 W** |

We used 16 V as the reference voltage for comparing packs. At that voltage, the peak budget of 48 W calls for about 3.0 A from the two packs in series (48 W ÷ 16 V). We sized each converter separately using the current its own loads draw at its output voltage.

In driving tests with that configuration we measured a whole-car average of about **22 W**. An hour at that load takes 22 Wh. We compared packs rated around 30 Wh or higher because voltage can fall under load and pack protection can cut power before all the rated energy is available. The 48 W budget sizes the original car for short bursts. The 22 W measurement answers the separate question of how long a charge lasts.

#### Selecting the battery packs

The battery voltage sets the supply to the motor bridge, so it matters alongside energy and current. The table compares the representative packs we considered. Energy is rated, and current capability depends on the particular cells, contacts and pack protection.

| Battery option | Voltage and rated energy | Current and charging | Fit and replacement |
| --- | --- | --- | --- |
| Two LP-E6-format lithium-ion packs in series | Up to 16.8 V fully charged, about 44 Wh for the pair | Same current flows through both packs. Integrated pack protection and separate LP-E6-format chargers. | Two rigid cases fit in low bays with fixed contacts. Each pack slides out from below. |
| Four-cell RC lithium-polymer pack | 14.8 V nominal, about 33 Wh | High discharge capability. The four cells need balance charging. | Flat pouch needs mechanical support and retention. Changing it means unplugging the main lead. |
| Four-cell 18650 lithium-ion pack | 14.8 V nominal, about 38 Wh | Discharge capability depends on the cells and protection circuit. Charging depends on the pack design. | Cell arrangement is flexible, with a holder or enclosure and a connector to design. |
| Twelve-cell RC nickel-metal hydride pack | 14.4 V nominal, about 43 Wh | Can supply high current and uses a dedicated NiMH charger. | Durable cells, with lower specific energy and a bulkier pack for the space available. |

We chose LP-E6-format packs for their capacity, integrated protection and standard case. We could source affordable spares and design the carrier around a common shape and contact layout. Two packs in series give up to 16.8 V and about 44 Wh of rated energy (2 × 22 Wh). At the earlier 22 W average, 44 Wh ÷ 22 W gives a nominal two hours. In our test sessions a charged pair usually gives us a little over two hours with acceptable driving performance. [Battery carrier and contact layout](models/#battery-and-mainboard-carrier)

#### Pack voltage and drive response

After about 2.5 hours of testing on one pair of packs, the car fell short of its speed targets. Before changing the controller, we repeated the same speed requests with freshly charged packs. Optical Motion Tracking measured 0.624–0.632 m/s with the first pair and 0.707–0.711 m/s with the charged pair at a 0.70 m/s request. Across the four matched trials at 0.70 and 0.90 m/s, median absolute speed error fell from **0.085 to 0.019 m/s**. With the earlier packs, the feedback correction reached its four-percentage-point limit for 59–94% of the steady samples while total duty stayed below its 75% ceiling. That is why we checked the packs before changing the gains. [Matched speed and duty traces](docs/testing/drivetrain.md#battery-comparison)

During one Open test session we measured about **8.4 V per LP-E6 pack at the start and 6.6 V per pack at shutdown**, after roughly three hours with the Pi powered. From those endpoints and the recorded Pi uptime, we estimate that the two packs in series fell from about **15.1 to 14.3 V** over the 16 starts on the same layout. The settled clockwise duty rose from **71.2% to 76.0%** while the measured corner-entry speed fell by 0.07 m/s. The later runs spent 61–73% of their settled driving time at the duty ceiling. [Measured endpoints, estimate and matched Open runs](docs/testing/current-field-results.md#pack-voltage-and-open-drive-response)

The battery packs feed the DRV8871 H-bridge through the main power switch. The bridge sets motor direction and applies the brake. Pulse-width modulation (PWM) controls how long it applies battery voltage to the 12 V motor in each cycle, saving the space and losses of a high-current converter. At the motor's maximum-efficiency point, Pololu specifies 1.2 A at 12 V, or 12 V × 1.2 A = 14.4 W of electrical input. Pololu extrapolates a stall current of 5.0 A at 12 V, and Texas Instruments rates the bridge chip for 3.6 A peak. [Pololu motor specifications](https://www.pololu.com/product/4841/specs) · [DRV8871 datasheet](https://www.ti.com/lit/ds/symlink/drv8871.pdf)

These are three different operating conditions. The 14.4 W figure is one point on the current motor's data sheet. At stall the current would be much higher if the motor received 12 V continuously. In our circuit the bridge regulates current according to its limit setting, and the motor controller applies a separate duty ceiling. The battery sees the switched motor branch alongside the two regulated supplies. The chip's peak rating describes the bridge, while the matched drive comparison shows how pack condition affects speed control on the assembled car.

### Custom main board

Loose wiring made it easy to try modules on the prototype. Once we had chosen them, it made the car harder to service. Removing the Pi disturbed several connections, and the harness competed for the same space as the steering and sensor tower. We moved power distribution onto a four-layer mainboard that holds the converters, motor bridge, inertial sensor and plugs in fixed positions. We designed and assembled the mainboard and had the printed circuit board manufactured externally.

All three branches draw power from the battery packs through one main power switch. Closing it powers the car as required by WRO rule 9.10. The motor bridge receives battery voltage, the 5.1 V converter feeds the Pi and LiDAR, and the 8.4 V converter supplies the servo and fans. The servo can draw a short burst of current when it changes direction. Its own converter keeps that burst off the 5.1 V regulator that powers the Pi and LiDAR. [WRO general rules, §9.10](https://wro-association.org/wp-content/uploads/WRO-2026-Future-Engineers-Self-Driving-Cars-General-Rules.pdf#page=17)

![Power distribution from the series battery packs through the main power switch to the motor driver and the two converters, including the Pi header, LiDAR, camera, depth modules, 3.3 V sensors, servo and fans](schemes/competition-power-flow.svg)

*Power paths through the mainboard. The Pi receives 5.1 V at physical header pins 2 and 4. The board label `6VSRV` identifies the 8.4 V output. [Schematic and connector pinout](schemes/#board-connections-and-software-settings)*

The original 48 W budget guided the pack choice. For the current car, the table below gives the design allowances at each converter output, including the two USB depth modules. The drive bridge draws directly from the battery and regulates motor current separately. [Depth-module supply specification](https://wiki.dfrobot.com/sen0581/)

| Converter | Output load used for sizing | Rating margin |
| --- | --- | --- |
| 5.1 V logic, rated 5 A | 3.0 A for the Pi, 0.8 A for LiDAR startup and 0.5 A of supply allowance per USB depth module. Total **4.8 A**, about 24.5 W at the output. | 0.2 A above the combined allowance |
| 8.4 V steering and cooling, rated 3 A | 1.4 A for the servo near peak load and 0.25 A per fan. Total **1.9 A**, about 16 W at the output. | 1.1 A above the combined allowance |

During the Open discharge session, all 16 logged drives reached the third-lap stop. The start clocks and recorded uptimes were consistent with one Pi boot, and the median LiDAR arrival rate during navigation was 15.3 sweeps/s in every drive. [Open continuity records](docs/testing/field-evidence/#open-power-session-continuity)

| Mainboard top before module installation | Mainboard underside before module installation |
| --- | --- |
| ![M01 mainboard with the GPIO headers and edge connectors visible before fitting the plug-in modules](docs/figures/mainboard-before-modules-top.jpg) | ![Underside of the M01 mainboard showing the header joints and battery contacts before fitting the carrier](docs/figures/mainboard-before-modules-bottom.jpg) |

*The M01 mainboard before fitting the converters, Pi and printed battery carrier. The GPIO bridge mates with the headers on top. The two spring-contact blocks under the board project into the battery bays once the carrier is fitted.*

| Upper side of the mainboard | Battery carrier and underside converter |
| --- | --- |
| ![Raspberry Pi, GPIO bridge and converter on the populated upper side of the mainboard](docs/figures/mainboard-top.jpg) | ![The two battery bays and the underside converter on the populated mainboard](docs/figures/mainboard-bottom.jpg) |

*Populated mainboard from above and below. The underside view shows the battery bays and the contact pins at the centre divider.*

#### Battery carrier and service access

The LiDAR and camera tower, the nose, the rear drivetrain, and the mainboard with its battery carrier mount to the same chassis plate as separate assemblies. We can service the nose, which carries the two SEN0581 depth modules and floor-facing OTOS, without taking apart the tower or drivetrain. The Pi has its own mechanical support. A small bridge board connects its GPIO header to the mainboard, so we can lift the Pi out with the sensor and actuator harnesses still connected to the mainboard.

We soldered the battery contact pins directly to the mainboard. They project through the printed carrier into the two battery bays. Each pack slides in from underneath, meets the pins and clicks into its latch. We can swap packs without unplugging a lead or removing another assembly. [Carrier drawing and CAD](models/#battery-and-mainboard-carrier)

#### Hardware PWM

We chose Ubuntu 24.04 so we could use ROS 2 and the LiDAR driver. We still needed four hardware pulse-width modulation (PWM) outputs for the mainboard. The steering servo reads its position from pulse width, and each cycle of the motor signal lasts just 50 µs. We wanted the Pi's I/O hardware to generate those pulses while Linux schedules camera, LiDAR and control work. We tried community overlays on our installation and none gave us working outputs. We also tried a Python package that claimed hardware PWM support and found that it generated the pulses in software. We kept Ubuntu and implemented the hardware path ourselves.

Our device-tree overlay tells Linux at boot to enable the Pi 5's RP1 PWM controller and route its four channels to GPIO12, 13, 18 and 19. A startup service makes the channels available to the robot application. Our Python driver configures the individual periods and sets the pulse width or duty through Linux's PWM interface. The RP1 generates every pulse and keeps the programmed setting between software updates. Channel 0 commands the steering servo at **50 Hz**, channel 1 dims the front light at **1 kHz**, and channels 2 and 3 feed the two DRV8871 motor inputs at **20 kHz**. [Overlay and startup setup](config/pi5/#boot-configuration-and-pwm) · [Competition PWM driver](src/competition/src/prod/robot_core/hw_pwm.py#L311-L408)

The RP1 keeps generating pulses at the configured frequency. A new speed command changes the duty only after the control program writes it to Linux's PWM interface. In one driven parking approach, we matched 152 motor writes to the control tick that requested them. The median from tick start to the completed Linux write was **1.99 ms**, and the 95th percentile was **5.12 ms**. We use that software trace to separate command delivery from the car's subsequent movement. [Motor-write timing trace](docs/testing/control-timing.md#motor-writes-during-a-parking-approach)

#### Running the sensors under load

The Pi has to keep processing sensor data while the motor and steering are working. We drove the same course twice to see how much extra perception work the installed computer could handle on the move. In the second run it processed recorded colour images at 37.5 frames/s and depth data at 25 pairs/s. Both runs completed three laps and parked. Lap time changed from 31.30 to 31.37 s. We also measured how old the route plan was when the steering process read it. In 95% of sampled checks, the plan was at most **20.1 ms** old in the first run and **21.2 ms** old in the second. The drive controller kept receiving valid commands before its 60 ms timeout in both runs. [Moving-car test and timing traces](#timing-on-the-moving-car)

### Seeing the field

A traffic sign has to stand out from neighbouring returns before the planner can choose how to pass it. Seen head-on from 2 m, a 50 mm sign covers only 1.43° of the scan. We need several samples across that angle and a fresh view soon enough to act on it. Spinning the scanner faster reduces the wait for the next sweep. At a fixed number of measurements per second, it also increases the angle between samples, so fewer beams strike the sign. We looked for a high sample rate, enough return from the black walls, and a low housing that would fit beneath the camera and still scan the standard signs and bay barriers.

#### Selecting the LiDAR

The dark field walls also matter. The car depends on them for position corrections, including when it sees a wall at a shallow angle in a corner. We chose the Slamtec RPLIDAR S3 because it provides enough angular samples at 15 sweeps/s and fits above the front steering. It measures the time for a laser pulse to travel to a surface and back. Its specified range of up to 15 m at 10% reflectivity helped us compare scanners for dark surfaces. We then checked the returns at the angles the car actually sees while turning and parking.

| Scanner considered | Manufacturer scan specification | Consequence for our layout |
| --- | --- | --- |
| [RPLIDAR S3](https://www.slamtec.com/en/s3/spec) | Direct time of flight, 32,000 samples/s, 10–20 revolutions/s | The 55.6 mm square body fits under the camera. We selected 15 revolutions/s for the installed scanner. |
| [RPLIDAR S2](https://www.slamtec.com/en/s2/spec) | Direct time of flight, 32,000 samples/s, 10 revolutions/s typical | Similar sample throughput. At its typical scan rate, successive observations in one direction are 100 ms apart. The larger housing also takes more space at the front axle. |
| [RPLIDAR A2](https://www.slamtec.com/en/lidar/a2spec) | Triangulation, 8,000 or 16,000 samples/s by variant, 10 revolutions/s typical and up to 15 specified | Covers the field in range, but offers fewer samples per revolution at a comparable scan rate. The 76 mm body is wider than the S3. |

The Pi receives about **15 sweeps/s**. Each sweep contains 2,160 angular bins, one range entry for every 0.167° of rotation. In a stationary check of 23 sweeps, we measured 15.01 sweeps/s and counted 1,619–1,679 in-range returns per sweep. At 2 m, a 50 mm face viewed head-on spans about nine bins, with roughly 5.8 mm between samples. A face viewed at an angle spans fewer bins, and individual bins can lack a usable return. [Installed scan delivery](docs/testing/data/stationary-sensors-2026-11-23.json)

At 1 m/s the car travels about 67 mm during the 67 ms the LiDAR takes to complete one sweep at 15 Hz. The scanner measures one direction at a time, so returns near the end come from a different position than returns near the start. In a corner, the car also changes heading during the sweep. If we plot all the ranges using a single scanner position and a single car heading, a straight wall can appear tilted and two parallel walls can appear the wrong distance apart.

We correct this distortion by **deskewing** the sweep. We use the floor sensor's travel and heading measurements to estimate the scanner's position and orientation at the time of each return. From that position and orientation, we convert the return's measured distance and bearing into a point on the field map. We then fit wall lines to the corrected points.

![Timeline from the first to the last beam of a 15 Hz LiDAR sweep, with the midpoint marked](docs/figures/lidar-sweep-clock.svg)

*In the midpoint estimator, we date the fitted walls at the sweep midpoint. The result is available after the last beam arrives and the fit finishes.*

Across 479 sweeps from six recordings, deskewing reduced the 95th-percentile error in the measured distance between opposite walls from **45.4 to 13.0 mm**. That comparison tests the shape of the sweep. We use the field cameras in a separate test to check where the car is on the mat. [Beam-time comparison](docs/testing/lidar-motion.md)

While checking parking positions, we saw straight walls appear bowed even when the car was stationary. We compared the wall position inferred from beams that hit it at different angles. When the car was about 290 mm from the wall, beams within 6° of head-on placed it a median of 2.7 mm too close. At 45°–55° on the measured side, that error rose to 69.7 mm. We tested a correction for this angle-dependent error. It reduced the 95th-percentile position disagreement from 26.2 to 13.9 mm on runs left out of the fit. When we left out entire regions of the field, both methods gave 26.2 mm. We kept it experimental because the improvement disappeared when we tested it on wall regions excluded from the fit. [Stationary wall measurements and fit comparison](docs/testing/lidar-wall-response.md)

#### Selecting and placing the camera

The LiDAR already gives us a bearing. We need the camera to resolve the colour at that bearing even when the sign is beside the car. We mount one fisheye camera facing straight up. It needs a lens wide enough to see the horizon in every direction, with enough pixels in that part of the image to read the colour of a small sign. The other requirement was practical. We needed timestamped frames from the Pi 5 under Ubuntu and a lens mount that we could adapt without changing the capture pipeline.

| Camera option | Fit for the upward-facing mount |
| --- | --- |
| [Waveshare IMX219-200](https://docs.waveshare.com/IMX219-X-Camera#specifications) | Compact board with replaceable optics. The holder can be adapted for our lens, and we verified the IMX219 on the installed Ubuntu camera pipeline. |
| [Raspberry Pi Camera Module 3 Wide](https://www.raspberrypi.com/products/camera-module-3/) | Compact autofocus camera with a 120° diagonal field of view. The supplied optics cannot see the horizon when the camera points straight up. |
| [Raspberry Pi High Quality Camera, M12](https://www.raspberrypi.com/products/raspberry-pi-high-quality-camera/?variant=raspberry-pi-hq-camera-m12-mount) | Interchangeable lenses, with a larger board and a specified lens back-focus range starting at 2.6 mm. That mount does not suit our 2 mm back-focus lens as supplied. |

The two alternatives are catalogue comparisons. We needed to bring up the Pi 5's Camera Serial Interface (CSI) on the same Ubuntu installation as the LiDAR. We built Raspberry Pi's libcamera from source with the Pi 5 image-processing pipeline and Python bindings, and verified capture on the IMX219 before changing the optics. The camera manager uses the timestamp from that pipeline to index its rolling frame buffer. This lets a sign query find the frame closest to the time of the LiDAR observation even if the query runs later. [Camera build](config/pi5/#camera-libraries)

We shortened the threaded M12 holder from 12 to 9 mm so the Arducam LN010 fisheye lens sits close enough to the sensor. The carrier plate locates the board so that the lens stays over the LiDAR axis when we reassemble the tower. In the resulting image, horizontal directions form a ring and the upward view falls near the centre. A small shield reduces the light from overhead fixtures entering through that centre. At the rear the shark fin can enter the view, so the colour query excludes bearings within 30° of straight rearward. [Holder, carrier and mounting pattern](models/#camera-carrier-and-pcb-frame)

With the two sensors on a common axis, the horizontal bearing from the scanner identifies an angle around the image ring. We calibrate the difference between their zero angles with the car stationary. The recorded configuration adds 178.4° to the LiDAR bearing. The patch is the small area of the image we test for colour. We use the LiDAR range to size it because a sign occupies fewer pixels as it gets farther away. In one run, a range of 0.976 m gave a patch 2.27° wide. A sideways offset of just 20 mm at that range would shift the bearing by about 1.17°, roughly half the patch width. That is why the mount matters as much as the angular calibration. [Recorded sector and pixel mask](docs/testing/obstacle-decision.md#recorded-red-pillar) · [Alignment procedure](docs/operations/calibration-and-test-suites.md#camera-and-lidar-alignment)

The sign moves around the image ring as the car turns. Applying a LiDAR bearing to a frame from a different time can therefore put the patch on the background. We select the saved frame closest to the LiDAR observation time and check how far apart they are. Within the patch, we compare hue, the relative strength of the red and green channels, and the red–green coordinate in the Lab colour space. Using several colour tests helps when bright illumination makes hue alone ambiguous. In the recorded run, the first query had only 10 usable pixels out of 79 and needed 20 to return a colour. The map kept the sign's location while the car collected more observations. [Recorded sequence from detection to passing side](#from-bearing-to-passing-side)

![Onboard fisheye debug image showing the ring and a red-pillar query](docs/figures/pillar-classification-frame.png)

*Onboard fisheye debug frame from a separate recording. The red ray marks the part of the ring queried for colour. The numerical example above comes from its own query log.*

#### Adding depth below the scan plane

The S3 gives us distances in one horizontal plane. Its beam can pass above a low sign, and if it hits a taller sign it measures distance at only one height. We use the S3 to locate walls and standard signs. To distinguish sign heights, we need a forward-facing sensor that measures distance at several vertical positions on the same face. We compared a higher-resolution USB depth camera, the Synexens CS20, with compact time-of-flight modules that fit much closer to the front axle. The CS20 gave finer sampling on paper. Its recorded reference-calibration failures made the delivered depths hard to trust, and a wider camera would have been harder to package in the nose. [Depth alternatives and bench results](#measuring-the-height-of-a-sign)

The nose carries two outward-facing **DFRobot SEN0581** modules to cover both sides of the approach. Each outputs 100 × 100 depth images. In the installation check, the right module delivered about 17.5 frames/s over USB with its display off and 8.5 frames/s with the display on. We used USB-only mode for recording. The 90 s preview gave **1,561 valid packets** with a maximum host arrival gap of about 61 ms, while the Pi continued receiving the LiDAR, colour camera and primary floor sensor. [Depth and simultaneous sensor delivery](docs/testing/data/stationary-sensors-2026-11-23.json)

### Measuring motion

At 15 sweeps/s, a new view from the LiDAR takes about 67 ms. We need to steer and estimate motion within that interval, including along a wall whose distance hardly changes. A shaft encoder reports wheel rotation, so wheelspin can look like forward travel. A gyroscope can fill in the turn angle between sweeps, but it cannot measure distance on a straight. We chose the **SparkFun OTOS** because its downward-facing optical chip tracks the texture of the mat and its built-in inertial sensor measures rotation. At about 150 reads/s, the Pi gets a motion update roughly every 7 ms. [SparkFun hardware reference](https://docs.sparkfun.com/SparkFun_Optical_Tracking_Odometry_Sensor/hardware_overview/)

We found that the sensor could undercount travel even when reads arrived on time. To isolate the optics, we kept the same module, orientation and mat and changed the sensor-window height with the detachable front fixture. The field cameras gave us an independent displacement comparison through Optical Motion Tracking.

| Window above the mat | Median endpoint disagreement | 95th percentile |
| --- | ---: | ---: |
| 10 mm | 85 mm | 581 mm |
| 14 mm | 53 mm | 244 mm |
| 20 mm | 9 mm | 20 mm |

Those figures use **18 matched straight legs** at each height. The Pi read the sensor at nearly 150 Hz at all three heights, even where the sensor missed much of the travel. On a 1.10 m-radius turn at 1.55–1.75 m/s, the sensor reported less than 80% of the camera-measured travel in 30 of 77 windows at 27 mm and in none of 75 at 20 mm. We kept the 20 mm height for this mat. At higher speeds we still had to detect under-reading and coast or continue briefly on the qualified heading and LiDAR estimate. [Straight and turning measurements](#choosing-the-floor-sensor-height)

The floor sensor measures motion at a point near the front axle. During a turn that point sweeps sideways relative to the rear-axle midpoint used by the planner. We use the measured rotation and the sensor's position and angle to express its readings at the rear axle. The calibration used in the west-bay field tests places the tracking point 157.7 mm forward and 16.1 mm to the right of the rear-axle midpoint. [Driven calibration](src/competition/tools/measurement/profiles/otos-spare-h20-r180-straight-cal-v50.json)

In a stationary check of the revised nose, the relocated primary sensor returned data with its window 20 mm above the mat. We measured the board centre at 146.1 mm forward and 13.6 mm right of the rear-axle midpoint to record the installation. For the motion calculation we calibrate where the optics track the mat and the direction of the sensor's measurement axes. The secondary board mirrors the primary across the centreline and reads a different strip of the mat. Both boards have the same fixed I²C address, so separate buses let the Pi identify them and keep each sensor independently accessible. [Stationary installation record](docs/testing/data/stationary-sensors-2026-11-23.json) · [How we combine the readings](#two-floor-sensors-at-one-reference-point)

![Chassis with the LiDAR tower removed, exposing the red OTOS board beside the front wheel](docs/figures/otos-installation.jpg)

*The tower is removed to expose the floor sensor beside the front wheel and the opening through which it reads the mat.*

#### Choosing which motion readings to trust

With the original motor, our controller used the motor encoder for creep and as a fallback. For requests of 0.20 m/s or more it could use filtered OTOS speed when the reading was no older than 80 ms. When we fitted the Pololu, we recalibrated the relationship between encoder counts and distance. We then found a cost to processing the encoder edges on the Pi. In four straight legs at the same duty, the floor-sensor read rate fell to **93–99 Hz** with encoder acquisition running and recovered to about **150 Hz** with it disabled. In 95% of the sensor transactions, the data transfer itself took about half a millisecond or less. The longer gap came after a completed transfer, before the software could start the next read. We disabled edge acquisition in the encoder-off field build so the motion loop could get timely floor readings. [Original speed-feedback selection](src/previous-version/src/prod/robot_core/drivebase.py#L1294) · [Encoder on/off measurements](docs/testing/otos.md#read-rate)

The Drive/Brake controller uses the speed reported by the floor sensor when the readings pass its consistency checks. During a short gap it can use a speed estimate from the other usable onboard motion data. It brakes if it has no reliable speed to control against. We check the floor position increments against the reported velocity because the module can report small apparent speeds even when its position registers stay fixed. The mainboard also carries a separate BNO085 inertial measurement unit. The encoder-off field build uses the floor module's gyro in its localisation path. The BNO085 responded on the bus during the stationary installation check. [Near-rest sensor records](docs/testing/otos.md#checking-motion-near-rest)

#### Recording the sensors on the moving car

Full-resolution images are useful when we need to inspect a small sign during a pause. Logging every image at that size puts work on the same computer that has to keep steering. In the first observation-hold recording we used 512 × 512 frames during travel and 1,100 × 1,100 at the four observation holds. The camera ran at 15 frames/s. Between the first drive command and the parked state, it retained 532 frames alongside 5,314 OTOS reads and 532 LiDAR sweeps. Each verified hold had seven or eight full-size images and nine depth packets received during rest.

The later `e9e52` rehearsal ran the onboard camera at 30 frames/s. Its full capture retained 1,537 camera frames, including 195 full-size frames in the hold windows, and 119 depth packets around those holds. The native recorder reported no drops for the 5,595 OTOS reads and 613 LiDAR sweeps. The depth stream's frame numbers skipped or changed unexpectedly 57 times. The rehearsal captured all four onboard streams during a route with virtual signs and bay dividers, using onboard localisation. [Recording timings and counts](docs/testing/data/sensor-recording-2026-11-24.json)

### Build references

The [vehicle bill of materials](#vehicle-bill-of-materials) identifies the hardware and the [assembly guide](#electronics-and-sensors) shows how the sensors and board fit into the car. The [electrical reference](schemes/#wiring-checks-on-the-assembled-board) gives the interface and supply checks. The [drivetrain and sensor tests](docs/testing/README.md) identify the configurations behind each measurement.

## 3. Onboard software and localisation

The car has to aim for the next straight before it leaves the corner. If it has already seen a traffic sign there, it needs to remember where the sign stands and which side to pass on, even after it moves out of view. We store that information in a map whose coordinates stay fixed to the field. To put a new observation on that map, the car also needs to know where it was and which way it was pointing when it observed the sign. We describe the car's *pose* by the position of its rear-axle midpoint and the direction the car faces. The planner uses that same point for the route, and we can draw the outline of the car around it to check how much clearance the body has.

These tasks need different update rates. A confirmed sign can stay on the map for several laps. The estimated pose has to follow the car around every turn, and steering has to run on schedule even when the next LiDAR sweep is still being processed. On the Raspberry Pi 5, a dedicated receiver dates each LiDAR sweep, the localisation process estimates the car's pose, and the mission process uses the map and pose to plan the route. A separate motion process follows that route and is the only part of the program that writes to the steering servo and motor driver.

![Onboard data flow from wall returns, floor motion and camera observations to the authorised route and actuator outputs](docs/figures/onboard-software-flow.svg)

*Data flow in the west-bay timing build. Solid arrows carry sensor observations or navigation data. Dashed arrows show where the field supervisor and the planner's proposed action enter the checks that authorise motion.*

### Sensor processing and control

Each LiDAR beam measures a distance in a known direction. In one sweep, rows of measured points trace the walls, and a small group of neighbouring points in the driving lane can indicate a traffic sign. We use the walls, whose geometry we know, to estimate where the car is. Only then do we place candidate signs on the map and check their colour. This keeps changes in the car's estimated pose separate from decisions about where the signs stand.

#### Localisation from floor motion and walls

On a straight, the distance to a side wall and the angle at which the scanner sees it tell us the car's sideways position and heading. As the car moves parallel to the wall, both measurements stay the same. An end wall provides a reference for how far down the straight the car has travelled. Between these wall observations, the floor-facing Optical Tracking Odometry Sensor (OTOS) measures movement across the mat by tracking its surface texture. Its gyroscope measures how quickly the car turns. These readings let us update the pose between sweeps. Errors accumulate as we add up the measured movement, so we use the known positions of the walls to correct that drift.

A sweep takes about 67 ms at 15 revolutions per second. At 1 m/s the car moves 67 mm during that sweep, so the scanner measures successive points from different positions. The problem is largest in a turn, when the scanner's heading also changes. Plotting every point as though it came from one pose distorts the apparent shape and spacing of the walls. To correct this distortion, we *deskew* the sweep. The receiver puts the scan start and beam intervals on the same clock as the car's motion estimate. We place each point using the estimated pose at the time its beam was measured, then express the points together as viewed from the pose at the middle of the sweep. The wall fit therefore describes the car at that midpoint. [Receiver timestamps and beam timing](src/competition/src/prod/robot_core/lidar_source_process.py#L12-L27)

We checked deskewing against opposing walls because their separation is fixed even when the scanner moves. We replayed the same returns three ways, with a single pose for the whole sweep, with the beam times in order, and with those times reversed. We fitted each wall as a separate line and compared the apparent width with the known width of the field.

![Independently fitted outer-wall lines from one measured sweep under three beam-time projections](docs/figures/lidar-wall-pair-example.svg)

*An example sweep at 1.73 m/s measured by Optical Motion Tracking. The panels show the same retained points before motion correction, with beam-time correction and with the beam times reversed.*

Across 479 paired sweeps from six recordings at optical speeds of at least 1.4 m/s, the 95th-percentile wall-separation error fell from **45.4 mm to 13.0 mm** with beam-time correction. Reversing the time order raised it to 90.7 mm, which also checked that the correction used the direction of motion correctly. A common shift of both fitted lines would leave their separation unchanged. To check position on the mat separately, we compared the onboard estimates with the rear-axle trajectory from the field cameras. On the last lap of one supervised four-lap run, at a measured steady median speed of 1.23 m/s, the median position disagreement was **232 mm** for OTOS alone and **25 mm** for the combined estimate, using the same recorded floor motion and optical reference. [Wall-pair experiment](docs/testing/lidar-motion.md) · [Independent lap comparison](#lap-tests)

The wall fit takes time to calculate. By the time it is available, the car is already farther along the route. The estimator compares the wall-based position with the position it saved for the sweep midpoint, corrects that earlier estimate, then reapplies the motion measured since the midpoint to recover the current pose. When floor motion is reliable, we limit how far one wall fit can shift the position. We allow a larger correction when recent fits agree about which way and how far to move it. This keeps one misleading fit from sending the steering controller towards a position the car never occupied. [Midpoint update and agreement check](src/competition/tools/measurement/integrated_localization.py#L277-L320)

#### Two floor sensors at one reference point

The floor sensor has to keep measuring when the car crosses a patch of mat that is hard to track. With two OTOS units on opposite sides of the chassis centreline, the sensors read different strips of the mat, so one can supply motion when the other loses a reliable reading. In a turn, the outside unit travels farther even when both are working correctly. To tell that expected difference from a fault, we use each unit's mounting position and angle to express its motion at the rear-axle midpoint. The readers timestamp their measurements on the Pi's clock so we can compare the same time interval. With both readings fresh and consistent, we average them to reduce the effect of noise from either strip.

The Pi reads both units over I²C, a bus that identifies devices by address. The two units have the same fixed address, so each uses a separate bus and an independent reader. If one reader stalls or reports unreliable movement, the software can continue with the other unit's qualified readings. It adds each new movement to the existing estimate, preserving the car's position when it changes sources. If the readings disagree and neither source can be ruled out, the software withholds the disputed motion. When the gyroscope readings still qualify, they remain available to the LiDAR-assisted estimator. The same map and command checks govern how long the car can keep moving. [Dual-sensor setup](config/pi5/#second-otos)

#### Obstacle state and control

We first measure the direction and distance to a possible sign with the LiDAR. The upward-facing fisheye camera sees all the way around the car, so we use the measured direction to find the corresponding patch in the camera frame closest in time to the range measurement. Once the colour check confirms red or green, the candidate's range, direction and the car's estimated pose locate it on the field map. The planner now knows which side to pass. For example, the last sign before a corner can require an outside entry while the first sign on the next straight requires an inside exit. Remembering both sign positions lets us plan that change across the corner even if the two signs were confirmed in different sweeps. [From bearing to passing side](#from-bearing-to-passing-side)

### From the mission command to the PWM outputs

At 100 Hz the motion process is scheduled to update the steering and motor every 10 ms. A wall fit can take several of those intervals, so we moved scan reception and fitting out of the loop that writes the outputs. Floor motion is different. Steering needs the latest floor readings on nearly every update. We tried putting floor-sensor acquisition in another process as well. On the stationary car, that reduced the 99th-percentile gap between consecutive reads from 10.89 to 7.38 ms. On the moving car, the reader still produced 150 samples/s, while the steering process received about 138 samples/s and the queue dropped 427 readings. By the time steering submitted an output, the associated floor reading was up to **117.4 ms** old for 95% of the samples. Measuring the age at the output showed a delay that the sensor's read rate alone did not reveal. [Floor-sensor timing comparison](docs/testing/control-timing.md#floor-motion-and-steering)

We put floor-motion acquisition, short-term pose updates, steering and speed control in the same motion process to remove that transfer. The mission process sends the path to follow and the target speed. The motion process uses its latest qualified pose to calculate steering and its velocity estimate to adjust the motor duty around the calibrated value. The Pi's hardware pulse-width modulation (PWM) peripheral keeps issuing the programmed pulses between updates. The motion process therefore checks whether it still has permission to drive and actively requests braking when that permission expires. [Motor calibration and applied duty](docs/testing/drivetrain.md#competition-speed-feedforward)

If two speed requests arrive before the next output update, the writer needs the newest one. A stop can also arrive in that interval, followed by another speed request. To make sure the writer sees the stop, the sending process copies the last stop and a counter that changes on each stop into every new request. It prepares the data in shared memory and takes a short lock to make the completed request visible. The writer checks the trial supervisor and safety inputs independently of the route calculation, so closing the supervisor can still stop a trial while the planner is busy. [Latest-command handoff and stop handling](src/competition/src/prod/robot_core/motion_process.py#L28-L83)

**Code · Check motion permission and preserve a stop.** [Release source](src/competition/src/prod/robot_core/motion_process.py#L196-L205)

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

#### Time limits and recovery

A new speed command tells us the planner is running. It cannot tell us how old the underlying wall measurement is or how long the writer may safely apply that command. We track all three times separately. We initially limited how far the car could travel between usable wall observations. That distance is itself measured by floor odometry and accumulates more slowly at low speed. We now use the time since the wall observation to limit how long the steering can rely on it. The distance still helps us work out what happened when reviewing a drive.

| Check at the car | What it controls |
| --- | --- |
| Age of the last **accepted wall fit**, timed from the sweep midpoint | With usable floor motion the car can continue on the relative estimate between fits. At **200 ms** the field build requests coasting when that estimate still qualifies. At **300 ms** it rejects the stale estimate and brakes. A newly accepted fit can restore map support, subject to the other pose and motion checks. |
| Age of the **navigation plan** | Steering can keep following the most recent reference while it is valid. A freshly transferred motion packet carries the original plan deadline, so it cannot make an expired route decision current again. |
| Validity of the **motion authorisation** | The **60 ms** watchdog bounds how long the actuator writer can use the issued command. If the checks that allowed motion used older sensor data, the field supervisor can set an earlier deadline. The output process checks both the deadline and independent stop inputs. |

We exercised the timing boundaries on the desktop by ageing an accepted wall fit while feeding fresh odometry. The estimator allowed relative motion at 199 ms, requested coasting at 200 ms and rejected the stale estimate at 300 ms. It accepted the next fresh fit, which tested the return path as well as the brake threshold. [Estimator boundary check](src/competition/check_map_support.py)

In the earlier distance-limited field run 2225a, one sweep took 80.8 ms from receipt to application. The longest interval between authorised output cycles was 14.4 ms. The oldest motion command across 4,325 authorised cycles was **41.4 ms**, leaving 18.6 ms to expiry. The localisation guard briefly requested coasting while the command watchdog still had margin. The car recovered speed, completed three laps and parked. [Recorded field run](docs/testing/field-2225a/)

In a later Open Challenge rehearsal, we deliberately disabled OTOS position and travel feedback and kept its gyroscope. The car used LiDAR wall observations and measured turning rate to estimate how it was moving, including its forward speed. It completed three laps and came to rest **18.11 s** after the planner first requested more than 0.20 m/s. All 1,764 propulsion updates used the LiDAR-and-gyroscope estimate for speed feedback. A second drive on a tighter line briefly lost a qualified pose after the estimator rejected a wall fit. The car braked, a fresh fit passed the geometry check and propulsion resumed once the estimate and command qualified again. [Open Challenge fallback and recovery](#open-challenge-motion-fallback-and-recovery)

### Challenge sequence

The planner needs the challenge, starting pose and direction before it can choose where to steer. In competition mode the start switch begins the stationary LiDAR check. The controller fits the long side and end walls to place the car on the field and work out which way it faces. It checks for the short parking-bay panels to distinguish an Obstacle start from an Open start. Once the pose qualifies, an Open run can join its first straight and an Obstacle run can turn out of the bay. [Startup observations and replay](#qualifying-the-pose-at-startup)

| Challenge | How the mission progresses |
| --- | --- |
| Open | The adaptive planner begins on the outside line and measures corridor widths on lap one. A confirmed wide straight can use the shorter inside line. The preset-route profile follows a previously checked line. Both count three laps from field position and stop inside the starting section. |
| Obstacle | On the first lap, confirmed signs set the passing side at their gates. The controller can hold while it gathers evidence for an unknown section. The following laps reuse the route. After the third lap, the controller stops alongside the bay and uses the measured pose to start parallel parking. |

The validation campaign exercised live sign recognition across layouts. The west-bay timing trials held the sign map fixed to compare processing load. The film walkthroughs follow the same control sequence from starting pose to finish, with the wall observations in Open and the sign observations and reverse entry in Obstacle. [Live-sign validation](#6-open-and-obstacle-validation) · [Challenge walkthroughs](video/)

### Configuration and diagnostics

To compare two drives, we need to know which calibration and controller settings each one used. Changing the motor calibration changes the duty needed for the same speed, and moving a floor sensor changes how its readings are referred to the rear axle. We keep the standard actuator settings in `DriveConfig`, application defaults in `perception.py` and run-specific settings in the field launcher. The source manifest records the code and calibration for the west-bay tests. During development we use the web display to inspect the car's current map and record timestamped decisions and outputs for later analysis. For the west-bay timing pair, we turned off the display, external tracking and raw recording to isolate the two processing loads. [Source and setup](#source-and-build-reference)

#### Module responsibilities

| Source in the field build | Role |
| --- | --- |
| `lidar_source_process.py`, `localization_process.py`, `competition_estimator.py` | Receive and date the scans. Combine wall fits and floor motion into a pose for steering. |
| `perception.py`, `cammanager.py` | Maintain the mission and sign state. Buffer camera frames and classify the patch associated with a LiDAR observation. |
| `navigation_global.py`, `navigation.py`, `corner_waypoints.json` | Construct the route and speed limits from lanes, gates and stored corner waypoints. |
| `motion_process.py`, `drivebase.py`, `hw_pwm.py` | Check authority, follow the reference, apply the motor and steering calibrations and own the hardware outputs. |
| `competition_parking.py`, `parking_control.py` | Sequence the parking manoeuvre and control the drive effort and braking at low speed. |

### Test programs

When steering responds late, we want to know where the delay occurs. We log when the observation was made, when the calculation finished and when the actuator received the resulting command. A replay preserves both the observation and availability times so it cannot give the controller a wall fit before the real car could use it. Camera recording has its own source of delay. A separate writer saves frames from a fixed number of shared-memory slots. If the writer falls behind and all slots are occupied, acquisition skips saving that frame and records the gap. We can then tell a drop in the recording apart from a late result used by the car. [Frame-writer handoff](src/competition/tools/measurement/process_writer.py#L230-L292)

#### Timing under load

We checked the architecture on the moving car because a replay can preserve input order while missing some of the work of a live drive. During a full-recording run with additional image and depth processing, the car recovered from five localisation stops and one command expiry before parking. A motor-inhibited replay of that tape did not reproduce the stops. The replay used a stationary camera scene and omitted the external tracking service and field timing observer.

We repeated the route with the same recording and processing workload and disabled encoder edge acquisition. The median interval between LiDAR arrivals stayed near 67 ms, while the 95th-percentile delay from scan receipt to accepted correction fell from **155.9 to 56.4 ms**. Lap coast requests dropped from 389 to zero. The logs also record one command expiry in each drive, at different points in the mission. This comparison supported keeping encoder acquisition off in the field build that uses OTOS for speed feedback. [Encoder-on and encoder-off field traces](models/simulink/mission-timing/README.md#what-happened-on-the-car)

We then ran the matched west-bay pair without raw recording or external tracking to compare the added perception work itself. With workers processing saved colour images at 37.5 frames/s and recorded depth at 25 pairs/s, the 95th-percentile plan age went from 20.1 to 21.2 ms. Neither drive expired a command. Both results describe a known layout, and the recorded inputs let us vary the workload independently of sign placement or visibility. [Moving-car timing and full-recording comparison](#timing-on-the-moving-car)

Optical Motion Tracking provides a separate observation of motion. In the supervised circle tests it supplied the stationary starting pose and a way to stop the car. During the drive, the estimator used OTOS increments, gyroscope readings and delayed wall fits to update the axle pose. The moving optical positions were reserved for comparison afterwards. In the integrated run 2225a the car also established its starting pose onboard. The cameras could still veto motion in that experiment, and we used their measured trajectories to compare the parked pose. [Measurement and replay tools](docs/testing/measurement-system.md)

## 4. Route planning and steering

The route through a corner depends on where the car is coming from and where it needs to be next. An outside pass at the end of one straight can leave too little room to reach an inside pass just after the turn. Our earlier planner could make a valid choice for each straight on its own and still give the car a poor line between them. We moved those decisions into a field map so the planner could look at both straights together and reuse what the car learned on the first lap.

The Open Challenge uses the walls to establish a clear route. The Obstacle Challenge also has to fit that route around signs with a prescribed passing side. In both cases the planner supplies a path for the midpoint of the rear axle. The steering controller then has to make the real car follow it at a speed that leaves room to turn, slow down or stop.

### Open Challenge corridor

The inner barrier can move into a straight and narrow the corridor. Before driving, the startup classifier fits the field walls across several stationary LiDAR sweeps. The walls establish the starting position and heading. Which side of the car the outer wall lies on determines clockwise or counterclockwise travel, and the bay panels distinguish an Obstacle start from an Open start. The inner wall alongside the car can also give the planner its first corridor width. [Startup geometry and tests](#qualifying-the-pose-at-startup)

The film follows how the car gets a view of all four sides. The inner face beside the starting zone is visible immediately. Where returns continue beyond the corner of the nominal one-metre-square barrier, the face extends into the next corridor. At the other end, returns from the far outer wall come through the space a barrier extension would occupy, providing positive evidence that the standard corridor is clear. The opposite extension becomes visible once the car advances past the first bend. The overlays use recorded scans to show that sequence. [Open film and wall observations](video/#open-film-and-wall-evidence)

The adaptive planner uses two lines for each straight. The outside line runs closer to the fixed outer wall, leaving room for the inner barrier while the width is unknown or confirmed narrow. When the LiDAR confirms a wide corridor, the planner can use the shorter inside line. Two lines give us a small set of straight and corner combinations to tune at race pace.

To measure width, we add the LiDAR distances to the two side walls. This cancels the effect of the car being off-centre when it is approximately parallel to the walls. The field pose assigns each reading to a straight. For each side, the estimator takes the median range in a 6° sector and requires at least four usable returns. It rejects measurements near corners, during quick turns or when the heading is too far from parallel. Widths of at least 0.80 m vote for a wide straight. Classification requires at least three votes and 70% agreement. A valid stationary measurement at the start counts as three votes.

In the recorded adaptive tests the outside rear-axle target sits 0.40 m in from the outer wall, and the inside target sits 0.80 m in. The planner applies a lane change from the preceding corner so the car leaves the bend already lined up for the next straight. A known starting width can shape the return corner on lap one. The classifier locks the width estimates as that lap ends, and any straight still unclassified keeps the outside line.

In two recorded Open runs with identical launch arguments, the mixed layout measured 0.95–0.96 m on three straights and the axle moved 0.30–0.40 m inwards on those straights between laps one and two. The narrow straight stayed in the outer lane. In the all-narrow layout all four sections retained the outer route. [Recorded Open trajectories](docs/testing/open-layout-matching.md#recorded-route-changes)

The controller counts laps at a gate in the starting straight using the car's field position. On the final return it requests braking and confirms the finish when the car is settled with its full footprint inside the starting section. We checked the full body outline along a fixed reference route so that we could compare steering and braking changes on the same line. [Finish logic](src/competition/src/prod/robot_core/perception.py#L2615-L2636) · [Fixed-route geometry and field checks](#checking-the-open-route-against-the-body-outline)

### Finding and confirming pillars

We start from the fixed markings on the mat. Each eligible traffic-sign position is a *slot*. Once the car has a field pose, it can look for a compact group of LiDAR returns near those positions. A new view of the same sign can then support the same entry in the map. That arrangement gives the camera a direction and a time to inspect, instead of asking it to identify and locate every coloured object in view.

#### What a sweep can establish

The same sign spans more beam angles as it gets closer, so we expect more returns at short range. The threshold is nine at 0.35 m, five at 0.60 m and at least four farther away. We check how tightly the returns are grouped, then rank competing candidates by confidence, the points in excess of the threshold and how far they spread. The section filter keeps the strongest candidate and can retain a second when it lies at the opposite end of the straight. This preserves both ends of a two-sign layout while limiting competing hypotheses around the same part of the section. [Candidate selection in the field build](src/competition/src/prod/robot_core/perception.py#L11882-L11994)

A sign can disappear when it passes behind the inner barrier or the rear cable support. Treating every empty view as evidence of absence would clear the very information we want to keep for the next lap. Three supporting sweeps out of the last five establish occupancy. Clearing the slot instead requires six misses in eight eligible observations under the default settings, plus a low-speed wait. The software only counts a miss if the slot should have been visible. The car can already slow on an initial detection, creating time to settle the passing side. [Occupancy and visibility checks](src/competition/src/prod/robot_core/perception.py#L5921-L6007)

#### From bearing to passing side

The LiDAR gives us range and bearing, and the fisheye image gives us colour. We use their alignment to turn the bearing into a narrow sector on the image ring and choose the buffered exposure closest to the observation. Turning moves the sign around that ring, so a stale image can place a similarly coloured background in the patch. The colour check uses pixel quality and hue as well as red–green separation. A moving query can provide early evidence. When the evidence is still weak, the car can slow or hold to obtain a fresh, distinct observation. The confirmation routine can adjust camera gain and wait for it to settle before querying again.

In one recorded clockwise run, the LiDAR first marked the slot occupied at 2.13 s. At 0.976 m the sign's estimated angular width was 2.27°. The transformed bearing put the query at 58.49° on the camera ring, selecting just 79 pixels. Ten met the brightness and saturation conditions. The classifier required 20 usable pixels for that query, so it waited for a better view instead of assigning a passing side from those ten.

![Camera-ring geometry and enlarged 79-pixel selection for the first query on the red pillar](docs/figures/june-camera-sector.svg)

*Blue marks the 79 pixels selected by the query. The plotted locations come from the logged geometry. The log records the pixel counts without retaining the individual intensities.*

The first query accepted as red came at 3.34 s, when 18 of 26 usable pixels voted red. A stationary observation during the parking exit made that red label persistent at 4.33 s. At 15.44 s the recorded steering plan was already targeting the inside lane, which is the right-hand pass in clockwise driving. The car locked the choice at 16.71 s. The steering request at the lock changed too little to queue a new servo write. The decision had already changed where the car was aiming. [Recorded queries and servo trace](docs/testing/obstacle-decision.md#from-steering-request-to-servo-pwm)

![Camera queries, rear-axle trajectory and steering command during the recorded red-pillar pass](docs/figures/obstacle-decision-june.svg)

*Colour evidence, the onset of the inside approach and the later gate lock. The field trace uses the onboard rear-axle pose, and the steering trace shows the requested angle.*

### Building a route

The planner needs to decide where the car should cross each sign position and whether it can reach the next one from there. The course gives us a finite set of sign positions. We use those positions to define where the planner makes lane choices, then join the chosen points with a path the car can steer through.

#### Gates, slots and lanes

The allowed sign positions give us three useful cross-sections on each straight. We call these *gates*. One crosses the centre of the straight and the other two are 0.50 m before and after it. A gate can contain a sign *slot* at either 0.40 or 0.60 m from the outer wall. On the parking straight, the rule excludes the three slots nearest the outer wall, so our map uses only the 0.60 m row there. Gate labels stay fixed in field coordinates. Driving direction decides the order in which the car reaches them. [Slot geometry](src/competition/src/prod/robot_core/perception.py#L11786-L11804) · [International parking-straight clarification](https://wro-association.org/competition/questions-answers/)

A *lane* is the distance from the outer wall to the axle target at a gate. It can differ from the sign's slot. There are five target offsets, spanning 0.20 to 0.80 m. To pass outside a sign at 0.40 m we use the 0.20 m lane. For an outside pass of a sign at 0.60 m the 0.40 m lane suffices. Both leave 0.20 m between the sign centre and the axle target at that gate. The clearance of the nose and wheels depends on the shape of the approach as well. [Lane selection](src/competition/src/prod/robot_core/navigation_global.py#L1993-L2017)

| Sign | Pass relative to travel | Clockwise | Counterclockwise |
| --- | --- | --- | --- |
| Red | Right | Inside | Outside |
| Green | Left | Outside | Inside |

| Lane target from the outer wall | 0.20 m | 0.40 m | 0.50 m | 0.60 m | 0.80 m |
| --- | --- | --- | --- | --- | --- |
| Planner name | Outer tight | Outer pass | Centre | Inner pass | Inner tight |

An empty gate can still influence the approach. A gate before a known sign can inherit its lane so the car starts lining up early. An empty middle gate usually contributes no waypoint in Obstacle mode. Its neighbours can then be joined in one smooth transition, as in panel A. If the middle gate has a sign and the final gate is empty, that final gate carries the passing lane towards the next corner. Panel B shows how the exit lane of one straight and the entry lane of the next supply the two ends of a turn. [Gate-to-waypoint rules](src/competition/src/prod/robot_core/navigation_global.py#L2020-L2148)

![Two plan views from the release geometry showing the five lanes, three gates and an adjoining corner with headed waypoints](docs/figures/route-gates-and-corner.svg)

*Counterclockwise examples sampled with the release planner. A, a red sign at the first gate calls for an outside pass and a green sign at the last gate calls for an inside pass. The connector runs through the empty middle gate without a waypoint there. B, an outer-pass to inner-pass transition from the right straight into the top straight. The blue paths represent the rear axle.*

**Code · Use the sign row to select the lane.** [Release source](src/competition/src/prod/robot_core/navigation_global.py#L2013-L2017)

```python
# row is the sign centre's distance from the outer wall, in metres.
if outer_pass:
    return ("outer_tight" if row <= 0.5 else "outer_pass"), reason
if inner_pass:
    return ("inner_pass" if row <= 0.5 else "inner_tight"), reason
return "center", reason
```

#### Two signs on one straight

In the six-sign clockwise rehearsal, the left straight in the planner's field coordinates had a red sign at its first gate and a green one at its last. The red centre was 0.40 m from the outer wall, so the clockwise inside pass uses a 0.60 m axle target. The green centre was already 0.60 m from the wall, so the outside pass uses a 0.40 m target. The two gates are a metre apart. The free middle gate leaves room to move the axle 0.20 m towards the outer wall between them. The axle targets define the passing sides. The body clearance depends on how the path joins them and on the steering response.

The figure places two signs from the six-sign course on the planner’s gate and lane geometry. The run records show how the car steers through that section and returns to the physical parking bay. The red-sign example above traces an onboard observation through to a passing decision. [Course layout and timing](docs/testing/field-recipes/)

![Plan view showing the red sign at the first gate, the green sign at the last and the two axle targets](docs/figures/two-signs-on-one-straight.svg)

*The sign positions and axle targets are to scale. The connecting curve illustrates the lane change.*

#### Corner templates and the editor

The lane pair gives the endpoints of a turn. It leaves us to choose where to begin steering and which way the car should point as it reaches the next straight. With five lanes at each end there are 25 possible pairs per direction. We store the configured turns around one reference corner. The same two coordinates, measured along the incoming and outgoing directions, locate a waypoint at any corner. Its heading rotates with the incoming straight. The planner can generate a turn when a pair has no saved template. The illustrated transition is the counterclockwise `outer_pass_to_inner_pass`. [Waypoint transformation](src/competition/src/prod/robot_core/navigation_global.py#L2589-L2592)

We built the browser-based corner waypoint editor to adjust entry, blend and exit positions directly on the field drawing. Moving a point changes where the path goes. Rotating its handle changes the heading through the point, which lets us start a turn earlier or arrive at the same point aligned with the next lane. The editor shows both lanes, can mirror a transition and saves positions and headings to the JSON file read by the planner. The editor and planner use different tangent weights, so we check the route sampled by the planner before driving. [Editor workflow](docs/testing/REPRODUCING.md#editing-a-corner-transition)

![Corner editor showing the counterclockwise outer-pass to inner-pass template and its three adjustable headings](docs/figures/corner-waypoint-editor.png)

*The archived transition in the corner waypoint editor. The handles control position and heading independently. The purple line is the editor's preview.*

The planner joins the waypoints with cubic Hermite curves. For each segment we give it two points and the direction the car should face at each one. The curve passes through both points with those directions, so adjoining segments meet without an abrupt change in heading. The planner checks sampled points against field boundaries, obstacle distances and passing-side constraints. When the car is too far off the reference, it can try a connector from its actual pose. An unchanged waypoint pair can reuse its sampled curve while progress and clearance checks still use current inputs. Editing the corner file or changing a gate lock can invalidate the waypoint list. [Runtime path and connector checks](src/competition/src/prod/robot_core/navigation_global.py#L3988-L4051)

#### Committing a gate choice

On the first lap a newly found sign may have a position and an uncertain colour. The planner can provisionally choose the side with the larger gap while the car is still gathering evidence. When the estimated axle crosses the gate, it locks a settled lane so following laps can approach consistently. The planner ignores sudden jumps in estimated progress when deciding which gate the car has crossed. Otherwise, a position correction could make the software count several crossings that the car never drove through. If the colour is unknown at passage, the field code stores the choice provisionally. Later matching evidence can confirm it, and the implementation can also commit the recorded provisional lane after the section is complete. We therefore check which evidence supported a pass separately from whether the route stayed locked. [Gate lock and pending-choice handling](src/competition/src/prod/robot_core/navigation_global.py#L2274-L2409)

![Screenshot of the robot's live map with a purple planned path, an orange driven path and red and green pillar positions](docs/figures/obstacle-live-map.png)

*Obstacle Challenge live map. Purple marks the planned route ahead and orange shows the axle path logged by the robot.*

#### Leaving room for the front of the car

A gate is crossed when the rear axle reaches it, by which time the nose is already farther along the straight. We exposed the difference in a closed-loop model by withholding a green sign until it came within 0.32 m. The first controller drove three laps and parked, yet passed 48.3 mm on the wrong side at the axle on its first attempt and its body touched the sign in the model. Once we measured the required side and checked the rotated body throughout each approach, a parked finish could no longer conceal the bad pass. The first recovery controller could stop and reverse to rebuild the approach. That fixed the passing side on lap one, but the front corner still touched on the two later laps because the preceding gate kept it in the old lane too long.

The later simulation candidate keeps the original crossing gate and inserts an axle waypoint on the required passing lane 150 mm earlier when a confirmed middle-gate sign calls for a lane change greater than 40 mm. It also uses a specific retreat from rest when a sign is ahead of the bumper and the car can clear the walls and other signs in reverse. The near clearance check requires at least 10 mm to the circle enclosing the sign. If the retreat cannot restore enough room, the car stays braked. All four tested start offsets made three correct passes and parked, with minimum modelled sign gaps of 18.8–20.0 mm. In four reconstructed validation drives the early-entry option preserved the previous planner's route decisions at all 5,798 updates. The simulation exercised the late-sign trigger. The replays checked that ordinary route decisions stayed consistent. [Late-sign results and reproduction](docs/testing/REPRODUCING.md#checking-the-late-sign-and-bay-start-comparisons)

![Three simulated revisions of the late green pass, scored at the axle crossing and at the closest approach of the body](docs/figures/late-green-passage.png)

*The retreat alone corrected all three axle crossings. Earlier lane entry gave the modelled body 19.3 mm clearance at its closest approach on lap two. The right panel shows each controller at its own closest pose.*

#### Checking a corner on the moving car

During the clockwise route rehearsals, we moved three corner waypoints another 50 mm west to gain room at a virtual sign on laps two and three. The preceding waypoint still pointed east, so the path briefly doubled back before continuing around the turn. The recorded axle at the sign's north–south coordinate instead ran 49 mm farther east on lap two and 35 mm on lap three. Projecting the body outline from the steering pose changed the estimated sign gaps from +20/+11 mm to −24/−17 mm. The negative gaps mean the modelled outline would overlap the virtual sign. The two traces also show a difference in slowdown timing.

We then laid out a tangent entry from the top straight and rotated the associated waypoint headings with the turn. A follow-up drive gave estimated sign gaps of **110 mm on both fast laps**. The closest estimated body gap to the inner barrier near the turn was about 58 mm on both, so the change gained space at the sign by spending it on the other side. The estimates use the onboard pose. The signs and parking dividers were virtual in these rehearsals. [Run comparison and measurement method](docs/testing/data/corner-rehearsal-2026-11-24.json)

![Planned and driven rear-axle lines before and after the waypoint shift, with a reconstructed tangent route](docs/figures/corner-rehearsal-sign-e.png)

*Top-right corner in field coordinates. Solid lines show planned geometry and dashed lines show the logged axle on lap two of the first two drives. The green line is the tangent revision's plan. The grey area is the inner barrier and E is the virtual sign.*

### Following the route

We wanted the same steering controller to follow a straight, a corner and a lane change around a traffic sign. Holding a fixed distance from a wall works on a straight, while a lane change deliberately varies that distance. Correcting only towards the closest point on the route would also leave the next bend out of the steering decision. We chose Pure Pursuit because it uses the shape of the planned route ahead and gives the front-steered car a curvature we can convert directly to a wheel angle.

The controller projects the rear axle onto the nearby part of the route, then advances along the route by the chosen lookahead distance. It uses the first sample beyond that point or the endpoint if the route ends sooner. The steering arc is the circle tangent to the car's heading that goes through that target. The straight chord from axle to target determines how sharply to turn. If the pose lies too far from the route, the fast steering update declines the projection. If the target coincides with the axle, it requests zero curvature to avoid dividing by a vanishing chord length.

In that calculation, `d` is the straight-line distance from the rear axle midpoint to the target. `y` is how far left or right the target lies when measured across the car. With left taken as positive, the curvature is `κ = 2y/d²`. A target 0.30 m away and 0.06 m left gives 1.33 m⁻¹, or a radius of 0.75 m. We turn that into an equivalent front-wheel angle with `atan(Lκ)`, using the 104 mm wheelbase. The steering sign, angle limit and smoothing are applied before DriveBase converts the request to a servo target. Changes below 0.004 on its normalised −1 to +1 scale can leave the previous servo target in place until a larger change or periodic refresh. Centre trim and the write sequence are applied in DriveBase. The logged request, queued target and applied pulse therefore tell us about three different steps in the steering chain. [Pure Pursuit reference](https://publications.ri.cmu.edu/implementation-of-the-pure-pursuit-path-tracking-algorithm) · [Recorded steering output](docs/testing/obstacle-decision.md#from-steering-request-to-servo-pwm)

**Code · Select by path distance and steer using the chord.** [Release source](src/competition/src/prod/robot_core/navigation_steering.py#L77-L87)

```python
lookahead = self.lookahead_m
if self.speed_schedule is not None:
    lookahead, _, _ = speed_lookahead(pose, *self.speed_schedule)
# Select by accumulated distance along the path.
index = min(len(self.points)-1, bisect_left(self.distances, progress+lookahead))
x, y = self.points[index]
dx, dy = x-pose.x, y-pose.y
norm_sq = dx*dx+dy*dy
if norm_sq <= 1e-6:
    return 0.0
heading = math.radians(pose.h)
# Project the chord onto the car's left axis and divide by chord length squared.
return 2.0*(-math.sin(heading)*dx+math.cos(heading)*dy)/norm_sq
```

![Pure Pursuit geometry showing the planned route, straight chord to the target and tangent steering arc](docs/figures/pure-pursuit-geometry.svg)

*Illustrative corner entry. The blue route supplies the target and the dashed arc shows the instantaneous steering solution.*

A short lookahead reacts strongly to sideways error. Increasing it with speed can reduce abrupt corrections on a straight, but a target deep into the next bend can also turn the car in early. We therefore set corner speed separately. Open uses a fixed lookahead of 0.38 m. In Obstacle driving the default grows from 0.16 m at rest to 0.44 m at 1.0 m/s, and stays there above that speed. The recorded red-sign pass gives one worked example. At 0.70 m/s the planner used a 0.356 m lookahead, requested −2.48° steering and sent a speed setpoint of 0.72 m/s. [Recorded gate passage](docs/testing/obstacle-decision.md#gate-choice-and-steering)

We also compared predicting the car's pose 40 ms and 100 ms ahead before applying the same steering calculation. Predicting ahead compensates for steering response time. A longer prediction also gives a brief heading error more influence. The 40 ms setting reduced steering and yaw variation on all six matched straights. At a 1.6 m/s request, steering-step RMS fell by 38% and yaw residual RMS by 28%, while both laps had a 95th-percentile path deviation of about 48 mm. We carried the shorter prediction into the next controller tests to calm the steering on straights. [Steering prediction experiment](#steering-prediction-on-straights)

### Speed, recovery and parking

By looking ahead at the lane sequence, the planner can lower its speed target before steering reaches the tightest part of the turn. In two recorded passes through the same locked corner, the planned inside-to-outside transition lowered the ceiling from 1.10 to 0.72 m/s before the largest steering request. The command ramps towards the lower target. In the current field build, the motor's forward Drive/Brake calibration and onboard speed feedback translate that target into duty. [Recorded corner speed limit](docs/testing/obstacle-decision.md#speed-limit-at-the-next-corner)

Each protective hold has a reason and a condition for driving again. If the colour is still uncertain, the planner can slow to collect more evidence or hold before the sign. It takes up the passing route when it has a qualified colour and enough room for the body to make the change. If the pose becomes unusable, the car brakes and waits for the estimator to qualify its position again. If the command expires, the motor writer brakes and needs fresh authorisation before applying another command. [Timing limits and recorded recovery](#time-limits-and-recovery)

In the live-sign campaign the car finished with a perpendicular reverse entry. For the parallel finish we work backwards from the desired parked pose to find the starting pose of the reverse turn. The lane stop establishes where that sequence begins. If it runs long, the last arc may be geometrically valid and still unreachable from the stopped pose. We check the stop before releasing the next move and use the recorded approach and settle data to diagnose misses. [Lane stop and parking handoff](#a-missed-lane-stop)

### Measuring the height of a sign

The International Final's optional Surprise Rule changes one sign's height and reverses its visible colour while keeping the base and position. For the modified sign, we have to pass on the side prescribed by its original colour. We can still use the camera for visible colour. The additional decision is whether the object is the normal 100 mm high or a modified 50 or 150 mm sign. A single horizontal LiDAR scan cannot measure that height, and a 50 mm sign can sit below the beam. [WRO Surprise Rule, §§2 and 4](https://wro-association.org/wp-content/uploads/WRO-2026-Future-Engineers-Extra-Task.pdf#page=2)

A height decision needs a foreground return associated with the sign, a floor reference and enough time to change the route. We compared depth sensors on fit at the front of the car, the data they deliver to the Pi and how early they can see a sign. The software has a rule helper that inverts colour for a qualified modified height and leaves ambiguous height unresolved. This conversion is independent of how well the car can measure height on the move. [Height and colour conversion](src/competition/src/prod/robot_core/international_rules.py#L45-L65)

| Approach | What it offered | What determined the choice |
| --- | --- | --- |
| [DFRobot SEN0581](https://www.dfrobot.com/product-2741.html) | 100 × 100 range samples, 70° × 60° nominal field of view, 0.15–1.5 m specified range, direct USB | Its small housing fits the nose and we could record and verify its packets on the Pi. Small signs still cover few pixels, so we tested it mounted. |
| [Synexens CS20 Dual](https://support.tofsensors.com/product/CS20/spec/CS20_Product_Manual_V1.3-EN.pdf) | Higher-resolution USB depth and infrared in 320 × 240 and 640 × 480 modes | The tested unit's reference download failed its checksum at both resolutions. Moving edges left displaced depth returns, and consecutive infrared frames often had identical payloads. |
| [DEPZ VL53L9CX USB](https://depz.ai/product/tof-sensor-module-vl53l9cx-usb) | Compact time-of-flight array with a higher advertised update rate | The supplier quoted about two months' lead time. We had no verified frame rate or format on the host. |
| Second forward colour camera | Clearer silhouette of a sign facing the robot | Inferring height from the image still requires calibrated rays and a range or other geometric reference. We considered it as a complement to depth. |

The classes are 50 mm apart, so a 25 mm error can reach the decision boundary. A 1° pitch error shifts the inferred height by about 26 mm at 1.5 m. That makes sensor pitch, the floor reference and the range scale as important as resolution. The live detector estimates the floor in the depth image and registers successive foreground observations against the car's timestamped pose. The planner receives a height only after the detector has associated the sign with a slot and qualified its visible colour. A short sign can qualify from repeated depth evidence and colour at the same slot even when the horizontal scan passes over it. [Onboard detector](src/competition/sign-detector/) · [Recorded passing-side results](#live-height-and-colour-during-driving)

We pointed the two housings outwards to cover both sides of the nose. The right receiving lens sits 174.1 mm ahead and 22.75 mm right of the rear axle midpoint, with its housing angled about 29° outwards. With a mirrored left unit and the nominal 70° horizontal field of view, the 58° difference in pointing gives 12° of angular overlap. The spacing of the lenses puts the start of that overlap about 216 mm ahead of them on the vehicle centreline. These coverage values are calculated from the housing geometry and the nominal field of view.

![Orthographic plan and front elevation with the vehicle centreline, depth camera housings and floor odometry boards](docs/figures/competition-nose-layout.svg)

*Views from the complete vehicle STEP. Dashed grey lines show the shell. Solid lines mark the depth housings and the two floor-odometry board positions. The west-bay timing pair used one OTOS in the earlier calibration position.*

#### Depth measurements on the bench and car

On the bench we placed three objects 1.87 m from the SEN0581, beyond its specified 1.5 m range. Across 76 frames the returns formed three vertical groups above the projected floor. Their upper edges shifted with the return-frequency threshold because only some frames contained usable points near the tops. Distinguishing groups of returns was possible in this setup. Measuring their physical height needs a calibrated pose and range scale.

![Depth frame and fraction of 76 frames containing a return above the floor at a measured distance of 1.87 m](docs/figures/depth-sign-bench.png)

*One depth frame and the fraction of frames with a return at each pixel. The dashed line marks the projected floor. Each short mark requires a return in at least half the frames and support in the next row.*

In another stationary recording, fixed exposure raised the median share of upper-band pixels within the sensor's code limits from 14.5% to 30.5%. Less than 0.2% of that band reported a distance of roughly 0.8–1.5 m. The code-range count includes background returns. The Pi timestamps each complete frame on arrival.

With the car stationary, the right mounted sensor delivered about 17.5 frames/s over USB at 100 × 100, versus about 8.5 frames/s with its LCD also active. The 90-second preview accepted 1,561 checksum-valid frames, with a maximum USB gap of 60.5 ms. About 68% of pixels in one saved parking-area frame had endpoint codes and were excluded as range measurements. The right module ran alongside the colour camera, LiDAR and primary OTOS. The left module was mounted and disconnected for this check. [Mounted sensor results](docs/testing/data/stationary-sensors-2026-11-23.json)

In the filmed run, the first pause follows the turn out of the bay. Three further pauses give the sensors a view into the next straights. In the last view, the LiDAR scan crosses the standard sign and passes over the short sign. The selected right-hand depth frame contains both returns. At about 865 mm range the short sign spans five rows, or about 50 mm of apparent height. Both signs appear red in the colour image. Under the Surprise Rule, the short red sign calls for the same passing side as a standard green sign. [Film observations and calculation](video/#obstacle-film-and-sensor-evidence)

![Recorded depth frame from the final observation hold. Two outlined clusters correspond to the 100 mm and 50 mm red signs. The nearer sign spans 33 rows and the farther sign spans five.](docs/figures/obstacle-film-short-sign-depth.png)

*Colours in the depth view show range. The outlines mark the pixels selected for the film analysis. Both signs are red in the separate colour image.*

We also isolated what earlier range information could do for the route. In a native Simulink trial we delayed the LiDAR sighting and supplied depth as an additional range observation. The speed cap started 100 ms earlier, with about 101 mm minimum clearance in both usable-sensor cases. When all depth pixels were invalid the trajectory matched the LiDAR-only case. The processor-load trial supplied recorded depth inputs. The observation-hold recording established that the right camera can deliver live range packets around a planned stop. [Bench ledger and range simulation](models/simulink/full-mission/field-test/DEPTH-RESERVE.md) · [Onboard rehearsal recording](#recording-the-sensors-on-the-moving-car)

## 5. Optical Motion Tracking

When the car runs wide, the first question is whether it steered away from the planned route or misjudged where it was. The onboard map cannot answer that on its own. The steering controller and the line on the map both use the same estimate. We built Optical Motion Tracking to measure the car from outside, using two cameras and reference markers fixed to the field. This lets us compare the path we planned, the path the robot estimated and the path the cameras observed, all in field coordinates.

We compare all three at the midpoint of the rear axle, the reference used by the planner. The marker is mounted farther back so it is easy to remove and can be seen from above the car. On a turn its centre follows a different curve from the axle. We need the marker's heading as well as its position to carry the measurement forward to the right point on the car.

### Camera setup

To cover the field at useful resolution within the available mounting height, we used two oblique views from our Logitech PTZ Pro 2 cameras. Each covered roughly half the mat with an overlap wide enough to see shared reference tags. We captured uncropped 1920 × 1080 images at a nominal 30 frames/s. Later we widened one view to cover the full mat and registered that view separately.

The cameras sit at different heights and angles. By fitting one image-to-field map for each camera, we can use the same coordinates without building two identical mounts. We fix the zoom and focus for a measurement and use short, manually set exposure to keep the moving marker edges sharp. Reopening the cameras can disturb their settings. We keep both streams open between measurements. The recordings preserve the original images, frame identities and timestamps so we can rerun the analysis without another drive.

| Stand-mounted camera | Boom-mounted camera |
| --- | --- |
| ![Logitech PTZ Pro 2 tilted downward from a vertical stand](docs/tracking/images/ptz-stand.jpg) | ![Logitech PTZ Pro 2 fitted to an angled boom with its cables routed along the support](docs/tracking/images/ptz-boom.jpg) |

*Two mounts used to place cameras above the mat. Each view is registered using the fixed field markers visible from that mount.*

### Marker detection

An ArUco marker is a black-and-white square whose pattern identifies the marker and its orientation. OpenCV's detector locates the corners to subpixel precision. The fixed markers give us correspondences between pixels and known points on the mat. The moving marker, ID9, supplies the four corners we need to locate and orient the car. The two frames below show decoded markers at different moments of the first drive.

![Camera 1 with all decoded markers outlined and the robot marker centre displayed](docs/tracking/images/camera-1-detections.jpg)

*Camera 1 at 12.02 s of the first drive. Green marks fixed reference tags, cyan the car marker and amber the shared tags. The arrows indicate the coded directions in the image.*

![Camera 2 with decoded field references and the moving robot marker outlined](docs/tracking/images/camera-2-detections.jpg)

*Camera 2 at 6.00 s. The marker-centre position uses the field mapping and the approximate correction for marker height.*

### Field geometry and markers

A printed mat gives us convenient features to find, but its installed dimensions matter to the comparison. Our mat consists of three joined strips, and several longitudinal spans measured 2990–2994 mm against a nominal 3000 mm. We measured the reference positions on the installed mat, including the offsets of the inner tags, so discrepancies in the field itself did not enter the comparison as apparent driving errors.

IDs 0–7 are the measured references for fitting. The field origin is the near-left reference on the inside of the wall used to align tag 0. In the original view, X increases to the right and Y towards the far end. We kept tags 27 and 28 out of both fits to check the two maps at shared positions. The robot carries ID9 from the same OpenCV `DICT_4X4_50` tag set. Its 85 mm black square sits on a rigid 100 mm plate with a 7.5 mm white border on each side. In the first-run installation its centre was 100.72 mm behind the axle midpoint, on the car's centreline. The measured plate edges sat about 4.5–5.3 mm above the mat.

### Camera calibration

Two equal lengths on the mat occupy different numbers of pixels when one is farther from an oblique camera. A *homography* is the perspective transformation that maps image points on the mat back to the field plane. We fitted it with a radial lens correction because a perspective transformation alone cannot account for how the lens bends straight lines near the image edges. To check whether the extra terms helped away from the points used for fitting, we withheld complete fixed tags and compared their estimated positions with the measured references. A change in framing requires a fresh field registration. If zoom or focus also changes, we check the lens correction on withheld points again. Neither the moving marker nor the onboard trajectory contributes to the spatial fit.

We map all four marker corners to the field, correct for the small height above the plane, and find the centre at the intersection of the diagonals. A simple average of the image corners can move the centre under perspective. The four corrected corners also give the marker's orientation. To get the rear-axle midpoint, we advance along the estimated car heading by the measured offset, 100.72 mm in the first-run installation. That offset rotates with the car. A 1° heading error would move the estimated axle by about 1.8 mm even if the marker centre were exact.

![Plan view of the marker-to-axle offset and side view of the raised-marker parallax correction](docs/tracking/images/tracking-reference-geometry.svg)

*Left, the marker-to-axle offset follows the vehicle heading. Right, the floor mapping gives the intersection of the camera ray with the mat. The height correction pulls it back along the ray to the marker plane. The side view exaggerates marker height.*

The first-run parallax model uses a nominal marker-centre height of 4.825 mm and the estimated camera mount positions. [Calibration and reference geometry](docs/tracking/USAGE.md#recorded-geometry-and-reference-points)

### Clock synchronisation

Even with an accurate map from pixels to the mat, we can get an apparent position error if we compare the camera image with the robot's estimate from a different instant. At 1 m/s, an offset of 30 ms puts two observations 30 mm apart along the direction of travel. For the first drive we used a common event that both systems could see. We flashed the robot's LEDs, then matched the visible transitions to their times in the robot log. Camera 2 gave 14 matched transitions across 10 pulses. The edge times still scattered by tens of milliseconds. The PC's frame-arrival time includes delivery and is not a direct measurement of exposure time.

We translated the robot's centred coordinates by (1500, 1500) mm into the field-corner frame, using the coordinate definitions. We kept spatial registration and the initial clock alignment independent of trajectory agreement. Later runs also log PC–Pi clock exchanges and camera frame timestamps. The exchanges tell us how far the PC and Pi clocks differ. The camera introduces a separate delay between the exposure and the moment its image reaches the PC. Some later studies use a stated pipeline allowance and recompute the result at shifted reference times. In the four-lap fusion study, moving the optical reference by −20 or +20 ms changed the 95th-percentile position disagreement from 35.8 mm to 31.4 or 57.3 mm. That sensitivity is why we state the time basis alongside a moving comparison. [Clock checks and sensitivity](docs/testing/measurement-system.md#clock-synchronisation)

### First measurements

Before using the cameras to judge a steering change, we needed to know how much disagreement the measuring system could introduce. A stationary marker lets us check the field mapping. Comparing the two cameras shows how much the result changes with the view. On a moving car we also vary the reference time, because even a small timing shift changes where we place the axle along the route.

| Check | What we compare | How we use it |
| --- | --- | --- |
| Static field registration | Withheld fixed tags and a separately placed stationary marker against their measured locations | Tests the image-to-field mapping without motion or clock alignment. |
| Camera-to-camera agreement | Separate camera estimates of the same position, with the camera identity retained | Shows how much the reference can change across views. Both cameras use the same field coordinates. |
| Timing sensitivity while moving | The same comparison after shifting the camera time by a known interval | Shows how far a speed or pose comparison can change when the measurements come from different instants. |

We first placed the marker centre at a measured (1550, 650) mm, at its operating height. This point was withheld from both the fit and the choice of calibration. With the marker stationary, clock alignment does not affect the comparison.

| Stationary result | Camera 1 | Camera 2 |
| --- | ---: | ---: |
| Frames with a detected marker | 242 of 242 | 241 of 241 |
| Centre error in X and Y | +1.77 mm, −0.08 mm | +0.79 mm, −0.46 mm |
| Frame-to-frame radial spread, 95th percentile of floor projection | 0.37 mm | 0.34 mm |

The centre estimates were 1.06 mm apart, comparable with the 1.5 mm placement uncertainty. The spread describes repeatability at that point. A displacement shared by both registrations would leave their agreement unchanged.

On the first drive we compared displacement between the stationary start and finish, using the rear axle in all three traces. We excluded an earlier start window that spanned position initialisation and used the settled interval before the first drive command. The fused OTOS and LiDAR displacement differed from the cameras by 6.4 mm, while OTOS alone differed by 145.9 mm. Different cameras saw the two endpoints, so the displacement includes cross-camera registration error. While the car was moving, the median camera-to-fused disagreement rose to about 66–90 mm across the two views. The larger along-track component is consistent with clock sensitivity. The sideways component also captures spatial disagreement. [First-run measurements and reference placement](tools/tracking/examples/first-run/)

### Live coverage and field use

Once we could recover a pose from a saved frame, we used the same geometry during supervised tests. The live service returns the camera identity, calibration identity and frame age with the pose. It checks the fixed references for a shifted view. If the primary camera loses the marker, the service can use the second camera where its calibration and fixed references still support a position measurement. If neither returns a usable measurement, the test has to tolerate the gap or stop.

During the west-side camera handoff, Camera 2 supplied 267 usable responses and Camera 1 supplied 58. The switch left 0.58 s between two valid responses, and the longest gap during that transfer was 0.90 s. At the stationary west endpoint, Camera 1 supplied all 30 requests from distinct frames. The two live registrations for the session gave root-mean-square errors of 15.9 mm for Camera 1 and 6.0 mm for Camera 2 on whole fixed tags withheld in turn. Those checks and the gaps explain why we keep the contributing camera's identity with each comparison. The car navigated the transfer with LiDAR and floor odometry. [West-side camera handoff and calibration records](docs/tracking/validation/west-transfer.json)

| Use in a test | What the cameras establish |
| --- | --- |
| Settle and compare endpoints | In integrated run `2225a`, the two settled axle estimates were about 23 mm apart. Both estimated poses placed the body inside the opening of the virtual bay. |
| Check sustained speed and distance | On 18 matched straight legs per height, optical endpoint measurements showed that raising the OTOS window from 10 to 20 mm reduced median along-track disagreement from 85 to 9 mm. The circle tests then compared travel at the same measured speed. |
| Test a change to the onboard estimate | Over four recorded missions, a replay using the LiDAR sweep midpoint gave median disagreement of 7.5–11.0 mm with Camera 2, compared with 20.4–23.3 mm with the old timing. Both estimates used the same accepted scans and were scored on the same qualified optical frames. The midpoint still improved each comparison when we shifted the optical reference by ±10 ms. |

Some supervised tests use the cameras to qualify a stationary start or stop a measurement. Their moving pose is still separate from the onboard estimator. In `2225a` the start pose came from the car and the cameras could veto motion. The west-bay timing pair also started from an onboard pose and ran without the tracking connection. The recorded corner rehearsals used onboard poses to estimate clearance. [Parking endpoints](#three-passes-and-a-first-attempt-park) · [Circle checks](#how-much-travel-does-the-sensor-retain-in-a-turn) · [Matched timing study](models/simulink/localization-timing/) · [Corner rehearsals](#checking-a-corner-on-the-moving-car)

### Software and setup

The offline replay helps us trace a disagreement back to its observation. It shows the fused and OTOS-only estimates alongside each camera's rear-axle trace, with the marker centre shown separately.

Each image panel identifies the actual source frame and its time difference from the selected cursor. If a camera loses the marker, its trace has a gap. The ten published keyframes are a sparse sample of the recording, so the displayed still can be seconds away from the selected time.

![Offline replay with onboard and optical position traces beside the original camera frames](docs/tracking/images/run-replay.jpg)

*Camera 2 sees the car marker in the displayed frame. Camera 1 has no detection at its own frame time and its position cell is empty.*

The setup guide covers the replay, camera registration and the detection overlay. It also distinguishes the nominal tag layout used for printing from the measured field geometry used in calculations. The marker PDFs supply the physical targets. The small replay includes the analysed observations and the original sample frames. [Replay and setup](docs/tracking/USAGE.md) · [Robot marker](docs/tracking/markers/Carltron-Robot-Marker-ID9-100mm-A4.pdf) · [Field markers](docs/tracking/markers/Carltron-Side-View-Tracking-Pack-A4-v3.pdf)

## 6. Open and Obstacle validation

We needed to know whether the car could put the whole Obstacle sequence together across repeated starts, from identifying the direction to choosing each passing side and parking. It completed **103 of 105 full Obstacle drives** in the live-sign campaign. Every drive began at the physical start switch. The onboard LiDAR classifier selected Obstacle mode and determined the driving direction. The car then found the signs, identified their colours and chose its own passing sides. It finished 60 of 61 clockwise drives and 43 of 44 counterclockwise drives. A finish meant three laps and a confirmed park. These runs used our German Final parking sequence, which reversed the car into the bay perpendicular to the wall. The two timeouts showed that the car could stop safely after losing its position but needed a better way to resume. The current controller retains the colour-to-lane decision and resumes once it qualifies a fresh LiDAR reference. [Startup and completion tally](docs/testing/data/physical-start-campaign.json)

For the International Final, we developed a parallel finish. This uses the same stop alongside the bay to start a different reverse manoeuvre, which turns the car into the bay and leaves it aligned with the wall. The Surprise Rule field campaign recorded **32 three-lap finishes with parking across 11 layouts**. In separate tests with the current motor, **112 of 119 approach-to-park attempts** finished with the entire car inside the bay. [Surprise Rule qualification](#surprise-rule-field-qualification) · [Standalone parking trial results](#recorded-bay-test-outcomes)

A finish tells us that the sequence worked on that drive. To find out how much of the route planner we had exercised, we also counted the transitions between straights. Passing outside the last sign on one straight and inside the first sign on the next can require a lane change through the corner. Moving a sign on the opposite side of the mat leaves that corner unchanged. We recorded those two kinds of evidence separately so we could choose the next layout for the transitions it added.

| Record | What we count | What it establishes |
| --- | --- | --- |
| Full-run validation | 32 Open and 105 Obstacle drives | Complete-run outcomes. All 32 Open runs finished, and 103 Obstacle runs completed three laps and parked. |
| Saved FE Test Suite export | 26 passing Open records and 78 Obstacle setup records | Coverage of the planner's layout classes, including two Obstacle records marked as issues. |

The two archives use different identifiers. We use the run logs for results and the saved planner records for layout coverage. [International integration trials](#10-international-course-integration)

### Obstacle layout coverage

We built the FE Test Suite to organise the next test while we were still at the mat. The browser shows the current layout, the walls or signs to move, and the directions and starts to run. The planner gives most weight to layouts that add untested combinations and subtracts a cost for each physical change. It also keeps issues available for retesting. That helped us spend more of a session driving cases that added evidence, with fewer changes to the field. We used the suite throughout the 32 Open and 105 Obstacle validation runs.

We updated the suite for the International Final and made it available for any team to use in the browser. It draws Open and Obstacle rounds under the international rules, including layouts with two traffic signs on a straight. With the optional Surprise Rule enabled, it marks the modified sign and shows which side the car must pass on. The German rules remain available for practice. [Use the FE Test Suite](https://carltron-aero.github.io/fe-test-suite/) · [Release and source code](https://github.com/carltron-aero/fe-test-suite/releases/tag/v1.1.0)

In the Obstacle test planner, each sign is identified by its colour, its row across the straight and its gate along the straight. We classify a corner by the pair of sign positions and colours on either side of it. Driving the same physical pair in either direction counts as the same pair in the campaign. Departures from the start zone are separate cases for each direction because they change the first sign the car encounters. For the one-sign-per-straight campaign, this reduces 10,368 physical layouts and 27,648 legal layout, direction and start combinations to 150 corner-pair classes and 96 directional zone-start classes. [Coverage rules and calculation](docs/testing/REPRODUCING.md#recalculating-planner-coverage)

#### Worked layout from the test suite

The saved layout `GI3-GI1-RO1-RO2` puts a green sign in the inner row at gate 1 on straight B and a red sign in the outer row at gate 1 on straight C. The export records a pass in both bay-start directions. Clockwise the car meets B before C. Counterclockwise it meets C before B. Both runs cover the same physical B–C pair. The clockwise and counterclockwise zone starts add different departure cases. The export records one issue and one pass for the counterclockwise zone start on this layout. It does not identify that issue with a particular telemetry run. [Saved setup and results](docs/testing/data/june-planner-coverage.json)

![FE Test Suite layout GI3-GI1-RO1-RO2 with the physical B–C corner marked for the two travel directions](docs/figures/june-planner-worked-layout.svg)

*The arrow shows the clockwise order around the shared corner. Sign markers are enlarged for legibility.*

#### Coverage achieved

The saved planner export contains 78 Obstacle records across 25 physical layouts and 74 distinct layout, direction and start combinations. Both directions and both start modes appear. Two records are marked as issues. The nine classes associated with those setups also appear in passing records. A class appearing in a passing record counts as covered, while the attempt history retains the issues.

| Obstacle class | Appeared in a passing record | Planner target |
| --- | ---: | ---: |
| Corner between two ordinary straights | 50 | 78 |
| Corner adjoining the start straight | 50 | 72 |
| Clockwise departure from the start zone | 21 | 48 |
| Counterclockwise departure from the start zone | 16 | 48 |
| Total | 137 | 246 |

![Coverage of ordinary corners, start-straight corners and zone starts in both directions](docs/figures/june-planner-coverage.svg)

*The triangular panel counts each unordered pair once. The sign codes use red or green, inner or outer, and gate 1–3. RI2 is a red sign at gate 2 in the inner row.*

Zone starts were the main gap in the saved Obstacle coverage. A passing record covered 100 of the 150 corner-pair classes, compared with 37 of the 96 directional departures.

For Open, the planner tracks corridor widths, the width pairs before and after a corner, driving direction and the zone start. The saved export covers 23 of 23 planned classes in 26 passing records across 10 physical layouts and 20 layout-and-start variants. The planner export contains setup results and the telemetry archive contains complete runs and times. They have different totals and no shared run identifier, so the coverage denominator and the run-completion denominator each come from their own archive. [Coverage reproduction](docs/testing/REPRODUCING.md#recalculating-planner-coverage)

### Validation runs

All 32 Open validation runs in this campaign finished. The car measured corridor widths on lap one and changed lanes where it had space. In Obstacle, **103 of 105 runs** completed three laps and parked after choosing a route from live sign detections. The median time to the three-lap stop command was **36.4 s**. The other two runs hit the time limit. [Check the results from the saved runs](REPRODUCE.md#check-the-published-results-on-a-desktop) · [64-placement Open qualification](#open-field-qualification)

![Recorded driving times for individual Obstacle runs, grouped by test phase, with confirmed finishes marked](docs/figures/june-obstacle-validation.svg)

*Each dot or cross represents one Obstacle drive. The horizontal lines mark the phase medians. The phase totals include drives with no recorded time and six development times above 120 s.*

Complete runs rose from 38 of 202 in development to 116 of 163 in integration and 103 of 105 in validation as we refined the car and drove different layouts. [Parallel-parking field runs](#physical-signs-and-bay-dividers)

#### Validation settings

The records for the 105 Obstacle runs contain 13 different lists of startup settings. Some lists explicitly set values the program already uses by default. Some repeat a setting, in which case the last value wins. We applied the argument parser for the campaign build to determine the effective settings. The 13 lists reduce to seven distinct configurations. All 51 runs with the campaign defaults reached the three-lap-and-park condition.

| Profile | Effective change from the published defaults | Three laps and parked |
| --- | --- | ---: |
| P1 | Published defaults | 51 / 51 |
| P2 | Allowed wall-match error on a single axis raised from 0.12 to 0.18 m | 23 / 24 |
| P3 | P2 with detailed wall-correction diagnostics at 20 Hz | 21 / 22 |
| P4 | P3 with the collision-check yaw-rate ceiling raised from 60 to 100°/s | 4 / 4 |
| P5 | P4 with the hard-stop check extending 0.24 m instead of 0.22 m | 2 / 2 |
| P6 | P4 with one hard-zone scan hit required instead of two | 1 / 1 |
| P7 | P4 with the collision warning depth reduced from 0.30 to 0.26 m | 1 / 1 |

The two timeouts occurred under P2 and P3. The layouts and field conditions changed alongside the settings, and the manifests carry no source commit. The profiles show what we exercised according to the archived parser. A controlled threshold comparison would hold the layout and field conditions fixed. [Saved arguments and parser check](docs/testing/REPRODUCING.md#matching-the-validation-settings)

### OTOS contamination

Both timeouts happened after one lap on the same dusty field. The log showed that recent wall scans had supplied no usable position correction in at least one direction. The controller stopped and widened the search to recover its field position. In the campaign build, five of the last six scans had to agree with the map within limits on both axes before the hold could end as settled.

Neither run logged any settled scans. The hold could also end on a timer, and in both cases it did so after about six seconds. The car then resumed normal guidance without a recovered wall reference. The near-field LiDAR guard subsequently triggered braking, and the recovery logic commanded reverse. In the P2 run that cycle repeated, and the log ends during the fourth braking episode. [Recovery trace and counting method](docs/testing/REPRODUCING.md#checking-the-two-recovery-traces)

![Applied motor duty and command phases after the localisation hold in the two validation timeouts](docs/figures/june-recovery-traces.svg)

*Shading identifies the commanded state. The solid line shows signed drive duty. Zero drive duty can coincide with active braking. The dashed line marks timer release and the dotted line marks the final logged sample.*

| Run | Hold duration | First LiDAR brake after guidance resumed | Brake / reverse episodes in saved trace |
| --- | ---: | ---: | ---: |
| P3 | 6.02 s | 2.54 s | 1 / 1 |
| P2 | 6.01 s | 2.23 s | 4 / 3 |

An Open run gives us a comparison from the same period. Its hold cleared after about two seconds with six settled scans, and the car completed the laps. Another Open run braked, reversed and crept before returning to normal driving. These runs show how the logged reasons let us distinguish a recovered position from a timed release. [Recorded Open interventions](docs/testing/open-layout-matching.md#recovering-during-an-open-run)

After each Obstacle timeout we found a particle lodged at the floor sensor's optical window. Cleaning it restored its expected behaviour. We added a window check before runs, and the traces showed why cleaning alone was insufficient as a recovery strategy. A timer could release propulsion while localisation was still invalid. The current controller checks the age of the last usable wall fit and lets the car bridge missing optical travel only while other motion cues still qualify. The later floor-sensor experiments also isolate mounting height as a separate source of under-reading. [Later controller checks](#time-limits-and-recovery) · [Floor-sensor tests](#choosing-the-floor-sensor-height)

## 7. Localisation at driving speed

When the car runs wide, we first check whether the steering controller has an accurate position estimate. We compare three lines through the same turn. The planner supplies the intended rear-axle path, Optical Motion Tracking measures the axle’s path on the mat, and the onboard estimate shows the position the controller uses. The difference between the camera and onboard positions measures disagreement about location. The distance from the camera position to the planned path measures how closely the car follows the curve. [Optical reference](#5-optical-motion-tracking)

We started with the measurement closest to the mat. A distance-scale adjustment can correct a consistent bias, but it cannot restore travel the floor sensor sometimes fails to register. Once we had checked the mounting height and the timing of the wall corrections, we could vary steering prediction and look for its effect in both the commands and the independent trajectory.

### Choosing the floor-sensor height

Missing motion can mean that the Pi is reading the floor sensor too slowly or that the sensor itself is undercounting travel over the mat. We checked the read rate first. In four straight legs at 80% duty, turning off reads from the motor encoder brought the floor sensor from 93–99 readings per second back to about 150. Transfers over the sensor's I²C connection were still short with the encoder on. The delay was in how long the Python reader took to run again. With the read rate restored, we could compare what the sensor measured at different heights.

To isolate the effect of sensor height, we need to change the window-to-mat distance while keeping the sensor position along the chassis and its orientation fixed. Interchangeable mounts on the removable front fixture let us do that on the same car. [How the fixtures attach](#replaceable-nose-and-test-fixture-mounts)

![OTOS board on a removable height-test fixture ahead of the steering axle](docs/figures/front-otos-height-fixture.jpg)

*The removable fixture used for the floor-sensor height trials.*

We kept the replacement module and its orientation fixed, and tested the window at 10, 14 and 20 mm above the same mat. At each height we compared stationary endpoints for 18 legs covering the same duty settings. The median absolute along-track difference between floor odometry and Optical Motion Tracking fell from 85 mm at 10 mm height to 53 mm at 14 mm and 9 mm at 20 mm. The corresponding 95th percentiles were 581, 244 and 20 mm, even though the reader stayed near 150 Hz throughout. We kept the 20 mm mount for the following trials. [Mounting measurements and exclusions](docs/testing/otos.md#mounting-height)

![Distance captured in powered travel and the independent endpoint check for all three OTOS mounting heights](docs/testing/images/mounting-heights.png)

#### How much travel does the sensor retain in a turn?

A height that works on a straight can still give too little measured travel when the car moves quickly and changes heading at the same time. We drove a clockwise circle of 1.10 m radius for 26 measurement laps at each of two heights. The floor sensor used the same calibration throughout. We compared the distance reported by OTOS and by the field camera in separate 200 ms windows and grouped the windows by measured speed. We counted a severe under-read when OTOS reported less than 80% of the camera distance with the camera timestamps shifted by −20, 0 and +20 ms.

| Optical speed | 20 mm window height | 27 mm window height |
| --- | ---: | ---: |
| 0.95–1.35 m/s | 98.4% median travel retained | 101.6% |
| 1.55–1.75 m/s | 0 severe windows out of 75 | 30 out of 77 |
| 1.95–2.15 m/s | 89.1% median travel retained | 24.1% |

Three interrupted attempts at 27 mm ended before completing a measurement lap. The windows describe the completed blocks and share the conditions of their laps. In a shorter comparison covering the same two blocks at 18 and 20 mm, the middle speed band gave 9/80 severe windows at 18 mm and 0/74 at 20 mm. The 18 mm trials used another pack and a new camera registration. We use **20 mm** on this surface. At the 2.0 m/s request, LiDAR and gyro fallback carried the estimate for 76.8% of the two laps. [Window data and calculation](docs/testing/field-2225a/#mounting-height)

![Optical travel retained by the floor sensor at three mounting heights, grouped by measured vehicle speed](docs/figures/otos-height-speed.png)

### Sensor fusion

The floor sensor reports small movements frequently. Adding them gives us the latest position, with any earlier distance errors still carried in the total. The LiDAR gives us a reference against fixed walls, but by the time the wall fit is ready, the car has moved since the scan. Replacing the current position with the wall-based position would erase that intervening travel from the estimate. We correct the saved pose at the sweep midpoint, then add back the motion measured since.

The floor sensor reports both its position and its velocity. We compared the change between consecutive position readings with the distance implied by its reported velocity over the same time. Near rest, the position stayed fixed while the velocity reading still indicated motion. This disagreement is useful for detecting bad data. We handle heading changes separately so we can still use the gyroscope when the measured distance is unreliable. [Floor sensor measurements near rest](docs/testing/otos.md#checking-motion-near-rest)

For the supervised circle tests, the estimator combines the floor sensor’s position increments and gyro readings with motion-compensated LiDAR wall matches. The curve estimate comes entirely from those two sensors. We recorded acceleration separately for analysis.

Optical Motion Tracking supplies the stationary starting pose and supervises the drive. After the start, the navigation estimate evolves from the onboard inputs. We use the moving camera observations to score that estimate afterwards. Comparisons therefore share the optically measured starting pose and the safety limits of the supervised test.

### OTOS calibration

Checking the sensor's distance scale requires a reference at both ends of a leg. The speed calibration suite captures LiDAR bursts after the car stops at each endpoint. We built a browser viewer for the diagnostic scan archive. It lets us align the endpoint returns to the field walls, compare the raw OTOS and fused trajectories, and save the alignment separately. The analysis script averages each set of aligned endpoint poses and compares their separation with the recorded OTOS travel. This makes the reference independent of the OTOS distance accumulated during the leg. It also keeps the manually chosen alignment visible for review and lets us revisit it without rerunning the drive. [Endpoint capture and analysis workflow](docs/operations/calibration-and-test-suites.md#drivebase-speed-calibration)

We also looked at whether a better OTOS calibration could reduce the remaining error. We tried a constant distance scale, a small angle correction and an adjustment to the sensor's offset from the axle. We compared the fits across development recordings to check whether an adjustment carried over between runs.

The recordings were concentrated around one speed and turning direction. We retained the existing scale, angle and offset and continued to correct the integrated position increments against LiDAR walls.

### Lap tests

After measuring the floor sensor in isolation, we wanted to see how localisation and steering behaved together as speed increased. We requested one lap at each speed from 1.0 to 1.3 m/s and used the field cameras to compare the axle with both the onboard estimate and the planned route.

![Requested and observed speed, and localisation disagreement over four completed laps](docs/testing/images/curve-pilot.png)

The robot completed all four laps. On the final lap, Optical Motion Tracking measured a steady median of about 1.23 m/s, with the controller at its 75% PWM limit for approximately 97% of the settled interval.

Across the run, we compared the rear-axle positions from the combined OTOS and LiDAR estimate with the positions measured by Optical Motion Tracking. With the original clock alignment, the median separation on the mat was 13.4 mm, and 95% of the comparisons were within 35.8 mm. On the last lap, the median was 232 mm for OTOS alone and 25 mm for the combined estimate. Both estimates use the same recorded motion and the same camera reference. [Effect of clock alignment](docs/testing/measurement-system.md#clock-synchronisation)

The camera trajectory also let us ask how closely the *physical car* followed its route on that final lap. Across 171 optical frames, the median distance from the observed axle to the planned path was **16 mm**, and 95% of observations were within **32 mm**. This is the path-following result at 1.23 m/s steady median speed. The 25 mm above compares two estimates of where the axle was at the same instant. [Per-lap measurements](tools/experiments/data/curve-pilots.json)

| Rear axle on the final lap | What we compared in the field plane | Result |
| --- | --- | --- |
| Localisation disagreement | Onboard pose and optical pose at matched times | 25 mm median with LiDAR and OTOS |
| Path following | Optical pose and nearest point on the planned route | 16 mm median and 32 mm at the 95th percentile |

In a later supervised run, the robot completed the 1.1, 1.2 and 1.3 m/s laps. It stopped in the first corner of the 1.4 m/s stage because the stopping envelope crossed its safety margin. [Stopping envelope](#stopping-checks)

### OTOS tracking errors

An earlier 1.4 m/s test stopped when OTOS reported a jump of about 22 mm backwards while its velocity reading still indicated forward movement. Over 200 ms, the distance from the position readings differed by about 60 mm from the distance implied by the velocity readings. The sensor's status byte was still `0x00`, so it had flagged no fault. We needed the controller to recognise the disagreement and recover from a short loss of reliable distance measurements.

In that test controller we added checks comparing position increments, reported velocity and the fused motion estimate already available at that time. If the translation becomes inconsistent, it temporarily ignores it while continuing to use the gyro and recent LiDAR observations. It allows this for up to 400 ms and requires 120 ms of clean increments before using translation normally again. If LiDAR support is missing or the interruption lasts too long, the test still stops. This optical-translation timer belongs to the circle-test controller. The later [field build's LiDAR age limits](src/competition/README.md#checking-the-field-build-off-the-robot) independently govern coasting and braking.

When we replayed the recorded incident, the new checks ignored the suspect translation for about 145 ms and then recovered. The checks issued no alerts on two comparison recordings. The recovery replay used the original braked trajectory and produced the same output up to each tick when we withheld later samples.

### Stopping checks

The later run stopped because of a prediction about where the car could travel during braking. The program estimates the car's path if it keeps turning and if it slides straight ahead. With 20 ms added to allow for older control data, the straight-slide estimate brought the car’s centre within about 230 mm of the wall, inside the 240 mm limit. The estimate with continued steering left about 472 mm of clearance, and the field cameras showed the car close to the intended centreline.

We then prepared a change to let these supervised tests continue when recent LiDAR, optical tracking, path alignment and measured yaw all support the turn. In that case, the straight-slide prediction is logged as a warning. The prediction with steering and the checks on actual boundaries, data age and faults remain active. We exercised that check on recorded states and with the car stationary.

### Speed and steering control

One fault crossed a boundary we had drawn in the software. Navigation could continue through a short loss of reliable floor translation, yet the earlier speed controller still watched the raw OTOS velocity and could stop on the same incident. We therefore gave the experimental speed controller the fused velocity available at that instant and retained raw OTOS in the log so we could see when the two diverged.

We first investigated the small side-to-side steering corrections on straights in replay. A longer lookahead where the next corner allowed it, together with a short steering filter, reduced changes between consecutive commands at the same recorded positions. The next field experiment used cameras to measure the car's response to a change in pose prediction. The test plan held the acceleration target at 1 m/s² while varying the speed target.

### Steering prediction on straights

Pure Pursuit chooses a point ahead on the route and computes a turn to reach it from the car's pose. Increasing the lookahead moves the target farther along the route. Predicting the pose instead moves the position and heading from which we calculate the turn. In v67 we advanced the estimated rear-axle pose along an arc using the current speed and measured yaw rate, then calculated the steering correction from that predicted pose. During a straight, a short yaw disturbance can rotate the predicted pose and change the correction even when the route ahead is straight. A longer prediction gives the disturbance more influence. We tested whether shortening that prediction made the car turn less from side to side.

We drove one clockwise session on the 3 m field with 0.50 m-radius corners, OTOS and LiDAR fusion, and the Pololu 4841 drivetrain. After a slow approach lap, we ran at 1.5 m/s requested with 100 ms and then 40 ms of prediction. At 1.6 m/s we reversed the order. The four laps shared the route, lookahead schedule, separate curvature feedforward and 85% duty limit.

On the same three straights at each speed, we measured how abruptly the controller changed its normalised steering command and how much the car's yaw rate varied. We used the root mean square of successive command changes and of the gyro yaw rate after removing a linear trend from each section. To assess path following separately, we measured the distance from the optically tracked rear axle to the planned route over each whole lap.

![Recorded rear-axle paths and matched straight steering and gyro traces for 40 and 100 ms prediction](docs/figures/pursuit-feedback-lead.svg)

*Laps 3 and 4 at the 1.6 m/s request. Every dot or cross on the left is an optical observation. The right panels show the same straight on each lap, aligned to the start of its measurement window.*

| Requested speed | Prediction | Optical speed, steady median | Steering step RMS | Detrended yaw RMS | Whole-lap cross-track P95 |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1.5 m/s | 100 ms | 1.53 m/s | 0.0168 | 38.7°/s | 75.8 mm |
| 1.5 m/s | 40 ms | 1.55 m/s | 0.0100 | 21.3°/s | 40.0 mm |
| 1.6 m/s | 40 ms | 1.61 m/s | 0.0108 | 29.4°/s | 47.5 mm |
| 1.6 m/s | 100 ms | 1.63 m/s | 0.0176 | 40.7°/s | 47.6 mm |

The 40 ms prediction reduced both straight-line metrics in all six matched sections. At the 1.6 m/s request, the median steering-step RMS fell by 38% and the median yaw residual RMS fell by 28%. The corresponding whole-lap cross-track P95 was 47.5 mm at 40 ms and 47.6 mm at 100 ms. The lower yaw variation supported using 40 ms for the next experimental controller tests. The 1.5 m/s pair also differed in cross-track deviation after acceleration. [Samples and calculation](docs/testing/REPRODUCING.md#checking-steering-prediction)

## 8. Parallel parking

We started with the space the car has to fit into. The bay is 200 mm deep, measured out from the wall. With a parallel finish, the car’s width fits across that depth. A perpendicular finish would put its full length across the same space. The bay length along the wall is 1.5 times the car’s measured parking length, including parts within 100 mm of the mat that can interact with the markers. To earn full parking points, the whole footprint must be inside, and the two wheels on the wall side must be within 20 mm of the same distance from the wall. That gave us a target for both the stopping position and the final heading. [Bay dimensions](https://wro-association.org/wp-content/uploads/WRO-2026-Future-Engineers-Self-Driving-Cars-General-Rules.pdf#page=8) · [Parking criteria](https://wro-association.org/wp-content/uploads/WRO-2026-Future-Engineers-Self-Driving-Cars-General-Rules.pdf#page=41) · [WRO measurement clarification](https://wro-association.org/competition/questions-answers/)

We worked backwards from that finish. Starting at the desired axle position and heading, we traced the final reverse turn back out of the bay. The other end of that arc gives us the position and heading the car needs before starting the final turn. We call this the staging pose. To reach it from a stop in the driving lane, the car reverses through an entry turn and then along a short straight. Throughout both turns the nose and rear corners swing beyond the axle path, so we check the swept body outline too.

This geometry suggested how to divide the tests. An inaccurate final turn would put the staging target in the wrong place for every approach. A late stop in the lane could make a perfectly calibrated target unreachable on one approach. We measured the final turn first, then the effort needed to start each leg and the distance needed to stop it. Finally we drove the complete manoeuvre from different lanes.

### Parking sequence and handoffs

| Step | What lets the controller advance |
| --- | --- |
| Brake in the approach lane | The car confirms it has stopped. It checks the measured pose against the starting conditions for the reverse entry, and realigns if a safe correction is available. |
| Reverse entry arc | The first turn brings the car towards the staging line. When the car has settled, the controller uses the measured end pose to choose the connector to staging. |
| Reverse to the staging pose | If a short trim or reverse connector cannot reach a suitable pose, the controller can move forward to gain room and try again. |
| Reverse into the bay | The controller checks the starting position and heading, the clearance through the final arc, and the stopped footprint before it reports a park. |

![Time spent braking, entering, restaging and making the final reverse turn in the two physical rehearsals](docs/figures/parking-handoff-rehearsals.svg)

*The car took a short trim in `a1616`. In `8eb24` it moved forward and reversed to a new staging pose before executing the final arc. The shaded intervals come from the logged controller states on a common time axis, beginning at the lane stop. [Recorded stages and configuration](docs/testing/data/obstacle-physical-rehearsals-2026-11-24.json)*

### Calibrating the final reverse arc

The staging pose depends on how far the rear axle moves during the final turn. We first modelled the turn with a symmetric 109.9 mm radius. If the car turns differently to the left and right or settles away from the end of the ideal arc, that model will give the planner the wrong staging point. We measured separate radii and endpoint offsets, then tested whether they improved predictions on 28 later endpoints. All three forecasts had the same camera-derived starting pose and requested final heading.

| Physical trial set | Scored endpoints | Symmetric radius | Radius by steering setting | Radius and endpoint offsets |
| --- | ---: | ---: | ---: | ---: |
| v38 | 16 | 11.0 mm | 9.7 mm | **2.5 mm** |
| v39 | 12 | 10.2 mm | 9.3 mm | **2.5 mm** |

Each value is the median distance between the predicted rear-axle endpoint and the position measured by Optical Motion Tracking after the car stopped. One v39 attempt stopped when the tracking data was too old and was repeated. Adjusting for where the axle settled at the end of the turn accounted for most of the improvement. These manoeuvres used targets marked in software, and all three forecasts were scored using the same camera measurements. [Calibration parameters, model and all trial results](models/simulink/parking-arc/)

![One matched reverse steering comparison and predicted and observed changes in target error across all ten pairs](docs/figures/parking-reverse-arc.svg)

*Left, the ends of two geometric forecasts and the observed endpoints of a matched pair in v38. The dotted segment applies the calibrated endpoint offset. Right, measured and predicted changes in distance to target for all ten pairs. Positive values favour selecting the steering setting.*

We also asked whether choosing a different steering setting for each finish was worth the added decision. In ten matched pairs, selecting among five settings improved eight physical endpoints over fixed steering at magnitude 0.80. The model predicted a **3.61 mm** median reduction in target error. On the mat the median gain was **1.60 mm**, with two losses of 1.56 and 0.45 mm. The larger improvement in the preceding test had come from predicting where a fixed turn would settle. We kept the steering magnitude fixed. The parking planner uses the measured radius for each direction and applies the corresponding endpoint offset when placing the staging target. We checked the resulting body clearances with settled optical poses.

### Launching the parking legs

In the v64 test, each parking leg started from rest. The earlier controller began at low motor duty and raised it until the car moved. We had measured that starting from rest takes more effort than keeping the car rolling. We set a launch duty for each leg. Once the car moved, the controller switched to the duty measured for its target speed and added a limited correction using measured speed. On the reverse entry turn, it started at 15% duty and used 13.1% as the rolling value for 0.15 m/s. Both figures are for Drive/Brake mode, which alternates powered motion with braking. [Starting and holding motion](docs/testing/drivetrain.md#starting-duty-and-hold-duty)

We tested three cycles per controller on approach lanes 50 and 60 cm from the outer wall. Both controllers used the same forward approach and 0.60 m/s speed limit. We timed each parking leg from the first logged drive request to the first sample where OTOS showed at least 2 mm of axle movement. Starting at that sample, the speed in the direction of travel also had to exceed 0.02 m/s for three readings in a row. We required both checks because in an earlier test the sensor had reported speed while its position readings stayed fixed. [Floor sensor readings near rest](docs/testing/otos.md#checking-motion-near-rest)

![Requested duty and initial OTOS displacement for the first two reverse entry arcs on the 60 cm lane](docs/figures/parking-launch-v64.svg)

*v64 reverse entry, the first two cycles on the 60 cm lane. The left panel shows the requested duty. The marked points on the right meet the displacement and speed criteria.*

| Parking leg | Legacy ramp (s) | Calibrated duty (s) |
| --- | ---: | ---: |
| Reverse entry arc | 1.029–1.248 | 0.093–0.113 |
| Reverse staging | 1.033–1.405 | 0.073–0.097 |
| Final parking turn | 0.934–1.020 | 0.125–0.126 |

All six cycles reached the parked pose in the test bay. Five also returned to the start. The last calibrated-duty cycle stopped on the return when the tracking guard reported stale data. Its parking launches remain in the comparison. The selected launch samples preserve the individual measurements and source hashes. The shorter launches in these six cycles support calibrating breakaway and rolling duty separately. This comparison measures launch latency on the test lanes. The later v95 trials below assess parked-pose error and clearance.

### Recorded bay-test outcomes

**112 of 119 approach-to-park cycles finished with the car’s footprint inside the bay.** We drove these trials with the current motor across 30 campaigns as we refined the controller. Each attempt exercised the approach, the lane stop and the reverse manoeuvre on the mat. We scored the parked footprint using the onboard or optical record against the defined bay boundaries. Seven attempts ended before a scored finish. [Per-cycle outcomes and counting method](docs/testing/REPRODUCING.md#counting-parallel-parking-results)

The standalone cycle let us repeat the parking manoeuvre from different approaches. In a full mission the route planner has to deliver the car to that same stop after lap three. We checked that handoff in the full Obstacle runs. [Full Obstacle missions](#full-run-validation)

### Choosing the reverse staging speed

A higher reverse speed is useful only if the car can still settle at the staging pose. On the wide approach, the car can keep reversing as it straightens out of the entry turn. On a tighter approach, we stop after that turn and check the next leg from the position and heading where the car actually settles. To test whether extra speed saved time on the wide lane, we kept the last 60 mm of clockwise staging at a 0.12 m/s target in v90 and varied the speed leading into that zone.

Four trials used an 80 cm lane, the rolling handoff and a 0.15 m/s entry setting. Increasing the staging setting from **0.30 to 0.40 m/s** raised peak OTOS speed from 0.302 to 0.410 m/s. The recorded interval from the lane stop to the staging endpoint fell from **4.15 to 3.48 s**. With the **0.50 m/s** setting, the two peaks rose to 0.473 and 0.475 m/s, and the staging endpoints came at **3.45 and 3.71 s**. The higher setting added peak speed, with little or variable gain in the complete interval. We selected 0.40 m/s for the clockwise 80 cm approach. These four trials support the selection for that geometry. They give little information about the variation of each setting across repeated runs.

![Measured reverse staging speed against remaining distance and each trial's elapsed staging interval](docs/figures/parking-staging-v90.svg)

*Clockwise v90, four rolling trials. The left panel shows native OTOS feedback during staging. The right panel includes the entry turn in the interval from lane stop to the staging endpoint.*

The full campaign parked in all 12 cycles across the 40, 50, 60 and 80 cm lanes and completed all 11 scheduled returns. Camera 2 supplied usable settled poses for 11 of the 12 parks. In those 11, the median rear-axle error relative to target was **5.5 mm** and the smallest projected margin to the virtual mouth was **17.2 mm**. The remaining park is retained in the completion count and has no optical margin. [Source records and calculation](docs/testing/REPRODUCING.md#checking-clockwise-parking-and-staging)

### Parked poses in four approaches

In four counterclockwise v95 tests, we started the manoeuvre from four different lanes. The car drove on the mat, with the bay boundaries represented in software. Camera 2 supplied 13 or 14 frames per finish to estimate the rear axle's position and heading after the car stopped. We placed the car's top-view outline at that measured position and angle. To find the clearance at the bay's open side, we subtracted the distance of the farthest corner or edge from the wall from the bay depth of 200 mm.

| Approach lane from outer wall | Rear axle distance from target | Absolute heading error | Margin to virtual mouth |
| --- | ---: | ---: | ---: |
| 40 cm | 3.2 mm | 0.70° | 20.6 mm |
| 80 cm | 5.2 mm | 0.08° | 24.9 mm |
| 60 cm | 5.8 mm | 0.20° | 25.2 mm |
| 50 cm | 6.0 mm | 1.51° | 23.0 mm |

![Projected body outline and clearance to the virtual bay mouth after the v95 40 cm approach](docs/figures/parking-footprint-v95.svg)

*The 40 cm approach had the smallest estimated mouth margin. At the settled Camera 2 pose, the rear axle was 113.8 mm from the wall and the farthest point of the projected outline was 179.4 mm from it.*

All four manoeuvres finished within the virtual bay. The controller paused and made a slower retry on the 40 and 60 cm approaches after its estimated position shifted. The settled onboard rear axle estimate differed from Camera 2 by 11–14 mm. The table reports heading error against the target and body margin at the final pose. The outline is a top-view model scaled to the vehicle dimensions. The experiment assesses settled fit against virtual boundaries. Clearance to physical markers during the manoeuvre and final wheel-to-wall distances require separate measurements.

### Comparing onboard and optical margins

How much clearance should the planner believe it has at the end of a park? A few millimetres of axle translation move every corner of the body, while a heading error can move one end closer to a barrier than the other. For each finish with a Camera 2 observation, we drew the same chassis outline twice. We placed it first where the onboard estimate said the car had stopped, then where the field camera measured it. In both cases we measured from the closest part of the outline to each edge of the 345 × 200 mm virtual bay. We had paired poses for 11 clockwise and four counterclockwise parks. The unobserved clockwise finish remains in the completion count.

![Onboard and optical outlines for the largest clockwise mouth discrepancy, with signed margin differences on each bay edge](docs/figures/parking-clearance-disagreement.svg)

*Left, the v90 60 cm finish with the largest mouth discrepancy. Right, the 15 paired finishes on all four edges. Positive values mean the onboard pose gave a larger margin. The 10 mm line marks the allowance used in the earlier geometry screen.*

The clockwise example gave **32.8 mm** to the mouth from the onboard pose and **17.6 mm** from the optical pose. Applying only the onboard axle translation to the optical pose accounts for almost the full **15.2 mm** difference. Changing the heading then moves that margin by less than 0.1 mm. In the counterclockwise campaign, the largest overestimate was **13.4 mm at the right end**, mostly due to the along-bay axle offset. The mouth was still the closest boundary in both sets.

Subtracting the earlier 10 mm allowance from every onboard margin would still leave at least one edge overestimated in **8 of 15** measured finishes. Using the largest counterclockwise discrepancy as an allowance for the clockwise set would miss one finish by 1.8 mm. For each virtual bay we calculated settled margins for every edge with that session's controller and camera calibration. That comparison motivated checking both directions before setting a clearance allowance. [Recorded poses and calculation](docs/testing/REPRODUCING.md#checking-settled-clearance)

### A missed lane stop

In the v96 test from the 50 cm lane, the car missed its stopping position before the first reverse turn. We checked speed and position separately because either can move the brake point. At about 48 mm of estimated distance remaining, the requested speed was down to 0.150 m/s while OTOS still reported 0.231 m/s. The position estimate had also fallen behind the observed progress. Four successive wall fits called for corrections of 28–36 mm, which the approach limited to 6 mm each.

![Recorded v96 approach speed before the brake write and rear axle positions relative to the target](docs/figures/parking-lane-stop.svg)

*v96 counterclockwise approach. Left, target speed and logged OTOS feedback before the first brake write. Right, the onboard pose at the end of the stop and the settled Camera 2 pose in field coordinates relative to the target. The inferred brake X subtracts the OTOS-measured travel during braking from the settled optical position.*

The optical estimate put the settled axle about 29 mm past the target and 20 mm farther from the outer wall. OTOS measured about 9 mm of along-lane motion after the brake write. Combining those readings puts the brake point roughly 19 mm beyond the target. That reconstruction identifies a late brake command as well as the remaining travel once braking began.

Over 0.56 s of the approach, Camera 2 measured 369 mm of forward travel, LiDAR wall fits gave 359 mm and the floor sensor reported 326 mm. The position used for steering was typically just 6.2 ms old, yet it could still be behind the car. Of 47 accepted wall fits, 39 reached the 6 mm limit on how much each could correct the estimate. We replayed the recording to see how different limits help the estimate catch up and how much bad data they let through from a single incorrect wall fit. [Translation replay](docs/testing/parking-translation.md)

The car then drove the **entry** arc from that displaced launch. The onboard estimate at the end of the arc differed by about 4 mm and 0.3° from the prediction initialised at the recorded launch pose. It arrived much farther from the nominal staging path because its launch position had already shifted. The direct connector from the recorded arc endpoint required 3.05 m⁻¹ of curvature against a 3.00 m⁻¹ limit. The recovery path available in that build was also rejected, and the run stopped before the final parking turn. In a later geometry replay, a revised pull-forward gave the reverse staging connector more room to straighten and reduced the required curvature to 0.99 m⁻¹. That is a result from the saved pose and vehicle model. The physical test results above belong to the earlier driven versions.

That diagnosis changed what we modelled. We kept the calibrated final turn and used the recorded approach speeds to test whether anticipating the slowdown would bring the axle to the lane target under better control. [Lane controller and brake sensitivity](models/simulink/parking-control/)

## 9. MATLAB and Simulink

### The Matrix

What if our car could drive on the real mat while seeing a slightly different field? We call our setup **the Matrix**, after the movie. It injects simulated readings into the obstacle detector’s live sensor inputs in real time, so the physical car reacts to the altered observations as it drives.

The same sign can be easy to recognise on one approach and hard to read on the next. A green face in shadow can be harder for the camera to classify. A narrow or angled face can return fewer LiDAR points. If the scanner finds the sign late, the car has less room to change lanes. If the scanner already sees the sign and the colour is still uncertain, the car may have to slow or hold while it waits for a decision.

We wanted to repeat an approach while changing just one of those conditions. On the mat, moving a sign changes both its distance and viewing angle. Changing the lighting can affect several signs at once. The Matrix gives us separate control of those observations while the real car steers and brakes on the mat. We can then follow the effect of one change from the first sensor reading to the line the car drives.

To place a virtual sign, we specify its position and size on the mat. From the current vehicle pose, the Matrix calculates the LiDAR ranges, left and right depth readings and fisheye pixels that the sign would produce. The Matrix merges those readings with the physical observations and preserves nearer returns. The detector still has to establish the sign’s position, colour and height before the planner can change the route. Localisation and the physical collision check use the original sensor data. [Sensor models and signal paths](models/simulink/full-mission/field-test/SENSOR-MISSION.md) · [Test on the moving car](#changing-the-route-through-an-empty-gate)

| Where we tested it | What the test showed |
| --- | --- |
| Closed-loop Simulink course | The original policy made 9 of 12 correct passes. The revised policy made 12 of 12 and increased clearance at the affected sign from 87 to 101 mm. [Compare the two policies](#a-colour-reading-from-the-wrong-pillar) |
| Moving car with injected observations | The revised colour reader rejected the unrelated red observations. Optical Motion Tracking confirmed the required-side pass on all three laps. [See the moving-car test](#checking-the-correction-on-the-moving-car) |
| Physical green sign at Layout 08 | With injection off, the car met all three preset first-approach tolerances. Sign qualification took 1.24 s longer than the saved prediction. [See the real-sign result](#would-a-real-sign-produce-the-same-result) |

#### Changing the route through an empty gate

We first wanted to see whether a change in the sensor data would make the car take a different line. On Layout 08 we chose an empty sign position at the entrance to the west straight and measured where the car crossed that line. We ran the same course clockwise with the same controller settings and a 0.95 m/s speed cap. In two drives the Matrix rendered a 50 × 50 × 100 mm sign at the same spot, red in one and green in the other. The third drive kept that spot empty in the sensor data so we could see where the car would go by default. We expected green to select the outer line and red to select the inner line, which is also the default there.

![Onboard rear-axle paths through the west gate across three laps for the virtual red sign, virtual green sign and empty gate](models/simulink/layout-08/matrix-sign-control.png)

| Observation at the gate | Planner result | Crossings on the selected line | Button press to parked confirmation |
| --- | --- | ---: | ---: |
| Virtual red sign | Confirmed red and selected the inner line | 3 of 3 | 39.61 s |
| Virtual green sign | Confirmed green and selected the outer line | 3 of 3 | 40.88 s |
| Empty gate | No sign qualified. The car stayed on the default inner line. | 3 of 3 | 40.17 s |

Each drive completed three laps and parallel parked. The first sign decisions arrived about **3.5 s before the first crossing**. The green drive moved the estimated rear-axle crossing **407–428 mm outward** compared with the empty gate across the three laps. A separate field camera showed a separation of roughly **26 pixels** at comparable image positions on all three laps. The red and empty drives took almost the same line, as expected. The red drive shows that the detector handed a red sign to the planner even though its selected line was already the default. [Watch the three runs side by side](models/simulink/layout-08/matrix-sign-control.mp4)

#### Would a real sign produce the same result?

The empty-gate control told us that the virtual sign could change the route. A real face can reflect light and LiDAR differently, so we wanted to see when the car would recognise a physical sign and whether it would still reach the same line. We placed a real 100 mm green sign at the same spot and ran with injection off. Before pressing the button, we saved the Simulink prediction and the tolerances for the first approach. The model uses a detector replay to predict when the sign decision reaches the planner, forward progress from the earlier virtual-green drive to time the crossing, and an axle tracking offset fitted from the red and empty drives to estimate where the axle crosses.

![The physically present green sign and the virtual green sign put the car on the outside line at the same west gate](models/simulink/layout-08/matrix-real-vs-virtual-green.png)

| First approach | Saved prediction | Physical sign | Acceptance tolerance |
| --- | ---: | ---: | ---: |
| Sign qualification | 3.39 s | 4.63 s | ±1.50 s |
| Gate crossing | 7.91 s | 7.65 s | ±1.25 s |
| Rear-axle field X at crossing | 0.228 m | 0.228 m | ±0.08 m |

The physical drive met all three tolerances, took the outer line on all three laps and parked in **43.28 s**. Although LiDAR and colour evidence appeared earlier for the real sign, the detector needed longer to confirm its height. The real sign qualified **1.24 s later than predicted**, leaving **3.02 s** before the crossing. The fused axle estimates place both crossings near the same point on the field. The camera independently shows the two trajectories within one pixel at the compared image positions. [Watch the real and virtual runs side by side](models/simulink/layout-08/matrix-real-vs-virtual-green.mp4)

For this gate the Matrix reproduced the line the car took with a real sign. The later height confirmation shows why we also check how much time the planner has left when the sign qualifies. To compare a change in approach speed or steering, we need the next observation to depend on how the car has just moved. That is the job of the closed-loop Simulink model in the next study. [Check the Layout 08 result in MATLAB](models/simulink/REPRODUCE.md#check-the-layout-08-controls-and-physical-sign) · [Download the Layout 08 reader kit](models/simulink/layout-08/Layout-08-reader-kit.zip)

### From a false colour reading to a revised passing policy

The planner acts on the colour it receives for a sign. A camera reading can be correct for the object in view and still send the car the wrong way if it belongs to a different object. We used the Matrix and Simulink to reproduce that situation and work out when the car should keep looking, approach slowly or hold its position.

#### A colour reading from the wrong pillar

Our car uses LiDAR to locate a pillar and looks for its colour in the corresponding sector of the fisheye image. We arranged for LiDAR to see a near green pillar before its face became visible to the camera. A farther red object was already visible in the same sector. We kept both objects and their reveal conditions fixed across the comparisons. Simulink advances the chassis after each command, so a change in speed or steering affects the next scan and camera view. MATLAB defines the cases and checks the passing side, the evidence available at the decision and the clearance. [Closed-loop model and sensor signals](models/simulink/full-mission/field-test/SENSOR-MISSION.md)

On a matched three-lap Simulink course, the original reader picked up red from the farther object before the near green face became visible. The planner used that reading and passed the green pillar on the wrong side on each lap. It parked after **9 of 12 correct passes**. To identify the source of the false readings, we removed background objects from reconstructed camera views one at a time. A single background pillar was enough to reproduce the false colour in all 21 selected exposures. [Matched mission traces](models/simulink/full-mission/field-test/SIGHTLINE.md) · [Reconstructed exposures](models/simulink/full-mission/field-test/SIGHTLINE.md#isolating-the-cause)

![Three simulated camera views of the same target with its green face hidden or visible and the red background pillar present or removed](models/simulink/full-mission/field-test/results/sightline-counterexample.png)

We changed the reader to accept a colour only if it appears where the lower face of the LiDAR target should be in the camera image. When the face was still hidden, we let the simulated car approach slowly if it had enough distance to stop. Checking the face alone rejected the unrelated colour and left the car stopped before the face became visible in all three delayed courses. With the slow approach alone, the car parked on all three courses, and every target decision used colour without the required evidence. With both changes, it confirmed the colour and passed correctly on all three courses. Across six cases fixed in advance, the original policy met one required outcome and the revised policy met all six, including two in which it was meant to hold because the colour was unavailable. [Case definitions](models/simulink/full-mission/field-test/results/sightline-frozen-fixtures.json) · [Component comparison and acceptance checks](models/simulink/full-mission/field-test/SIGHTLINE.md#isolating-the-cause)

On the matched clockwise course, the revised policy confirmed green, made **12 of 12 correct passes** and parked. Clearance at the affected pillar rose from 87 to 101 mm. The drive took 5.17 s longer and the smallest gap elsewhere on the course fell from 76 to 44 mm. Checking each pass and each gap shows both what improved at the target and what changed over the rest of the drive. [Decision and trajectory scores](models/simulink/full-mission/field-test/results/sightline-requirements-ledger.csv) · [Rerun the clockwise comparison](models/simulink/REPRODUCE.md#rerun-the-headline-pair-in-simulink) · [MATLAB verification code](models/simulink/matrix-project/matrixAuditMission.m)

#### Checking the correction on the moving car

The model showed why the approach and the colour reader worked together. On the car we wanted to see whether the reader itself could reject the farther red object during a real approach, so we kept the existing approach policy and fed the two readers the same exposures. We injected the near pillar into LiDAR and the farther red object into the live camera data, then delayed the near pillar's green face. The Pi projected LiDAR returns into the camera image at the time of exposure and applied the same lower-face check as in Simulink. Before green became visible, the original reader returned red on **33 exposures**. The revised reader rejected all 33 and retained all **38 green readings** once the face was visible.

The onboard planner used 12 of those green readings for its first confirmation. Optical Motion Tracking measured the rear axle about **200 mm to the left of the virtual pillar on each of three laps**, and the car parked. MATLAB can reconstruct the decision from the timestamped observations and the passes from the optical positions. This drive checked the colour reader in the isolated Pi build. We measured the effect of the new approach behaviour and its clearance trade-off in the matched Simulink test above. [Onboard source and recipe](models/simulink/full-mission/field-test/onboard/README.md) · [Recorded exposures and passes](models/simulink/full-mission/field-test/SIGHTLINE.md#paired-colour-readings-on-the-moving-car) · [Verify the drive in MATLAB](models/simulink/REPRODUCE.md#verify-the-moving-car-result)

During the physical Obstacle campaign, one short sign could also appear in two nearby image regions. Candidate 55 resolved that field case using the distribution of colour and the depth returns at the two possible sign positions. The route selected the required lane and the car confirmed a park on both repeats with the physical bay dividers in place. The field record traces the position choice and lane lock in the competition application. [Candidate 55 field comparison](docs/testing/combined-field-release.md#resolving-one-short-sign-assigned-to-two-positions)

![Original and revised colour readings on the same onboard exposures, with the three measured passes beside the virtual pillar](models/simulink/full-mission/field-test/results/live-sightline-decision.png)

#### Changing when a pillar becomes visible

Choosing the correct side still leaves the car with a distance in which to reach it. We wanted to find out how much that distance matters, so we first checked that we could change the camera’s view without changing when LiDAR saw the sign. We kept the pillar and the LiDAR settings fixed in Simulink and changed its image pixels from red to green in the second run. Both runs detected the pillar at 6.5 s and parked. The car passed on the right with the red view and on the left with the green view on all three laps. A desktop check exercised the same recolouring and timed reveal in the packaged Pi reader. [Fixed-pillar test and replay](models/simulink/full-mission/field-test/PILLAR-MATRIX.md#changing-the-view-of-an-existing-pillar) · [Compare the two simulated camera views](models/simulink/full-mission/field-test/matrix-replay/index.html)

![Simulated paths around the same red pillar when the camera receives red and green views](models/simulink/full-mission/field-test/results/existing-pillar-crossings.svg)

We then varied where the sign became visible. When we set both sensors to reveal it with the rear axle 300 mm from the sign line, the car passed correctly on all three laps and parked, with 74 mm minimum body clearance at the target. At 220 mm it eventually confirmed red and stopped short of passing. Giving LiDAR an earlier view in the 300 mm camera case made the car brake a few millimetres before the camera reveal line. The car had a range to the pillar and held there waiting for colour. [Reveal lines and first crossings](models/simulink/full-mission/field-test/PILLAR-MATRIX.md#position-triggered-visibility)

For the revised approach policy, we held the clockwise course and LiDAR settings fixed and varied the camera reveal line and delivery delay. At **320 mm** the car confirmed green, passed correctly on all three laps and parked with both **90 ms and 180 ms** of added delivery delay. At 240 and 280 mm, it held before the reveal line in all four tests, without committing to a colour or passing. At the closest point, the chassis was 146 mm from the pillar. This gives us a measured transition for the tested course and settings. [Six-case visibility comparison](models/simulink/full-mission/field-test/SIGHTLINE.md#reveal-distance-and-delivery-delay)

On the physical mat we first had to verify the test setup itself. One attempt started in Open Challenge mode on the empty mat, so the isolated build now waits for a fresh LiDAR sweep processed by the obstacle detector before departure. In a later red-pillar drive, the test software stopped generating the pillar's returns when the car turned. The logs showed why the planner could first confirm red, then lose the pillar and pass on the wrong side. Extending the generated returns through the lane change restored nine target detections when we replayed the original sweeps. The car then passed the virtual pillar on the right on all three laps in a repeat drive. [Startup and moving test records](models/simulink/full-mission/field-test/PILLAR-MATRIX.md#moving-car-with-a-virtual-pillar)

With that setup checked, we moved the red camera reveal line from **95 to 62 cm** and kept the LiDAR reveal fixed. The first usable red exposure was captured **0.39 s later** relative to the first LiDAR hit. The planner still confirmed red with the rear axle about 0.56 m before the pillar line and the car passed correctly on each lap before parking. The recorded timestamps let us check the time of the first usable exposure, the images used by the planner and the passage on the same drive. [Normal and delayed red runs](models/simulink/full-mission/field-test/PILLAR-MATRIX.md#moving-car-with-a-virtual-pillar)

![First LiDAR detection, usable camera exposure, colour confirmation and first crossing in the two moving red runs](models/simulink/full-mission/field-test/results/moving-transfer-timing.png)

The same optical scoring method gives **0 of 3** correct passes for the original red injection and **3 of 3** for each of the two revised runs. All three runs parked. Checking the side of the measured crossing exposes the failure that the finish alone would miss. The desktop audit reconstructs those crossings from the saved positions and checks which camera votes were available at commitment. [Reproduce the audit](REPRODUCE.md#check-the-published-results-on-a-desktop)

#### Camera timing on the car

Seeing the pillar and delivering a colour result to the planner are two separate events. We replayed the first window in which the planner collects colour readings, using archived camera results. The replay matched the outcome in **35 of 35 later-day holds** with a recorded decision. In 13 cases, the remaining readings in that window were already too few to give either colour a majority. The recorded counts showed this a median **3.43 s** before the planner's response, which identifies an opportunity to flag the hold earlier. [Recorded sign holds and Simulink monitor](models/simulink/sign-holds/)

We used the earlier recordings to estimate how long it took for a completed camera result to reach the planner's control update. Adding that lag reduced the median error in predicting when the update began from **62.3 to 17.6 ms** on 1,046 later votes from 31 runs. That gives us a measured basis for choosing which delays to test in Simulink. [Timing comparison](models/simulink/sign-holds/reproduced/timing-comparison.csv)

#### Other conditions we tested with the Matrix

We varied what each sensor reported during 74 replays of the same recorded approach, including two controls. We changed the pillar's size, shade or glare, limited its LiDAR returns per sweep, or switched those returns on and off across sweeps. With all eligible returns, both colours produced the correct route choice across four appearances. In one test, the detector still found the pillar with up to eight returns per sweep and the replay ended before a colour decision. With up to three returns per sweep, it missed the pillar. In separate tests, it detected a smaller pillar in all 12 sweeps without reading its colour and an intermittent pillar in four of 12 sweeps. [Appearance and return-count experiments](models/simulink/full-mission/field-test/PILLAR-MATRIX.md#results)

We also tested errors that affect localisation. In Simulink we altered LiDAR ranges to make a wall appear in a different position, or added a range error that varied with scan angle. We then measured how the estimated pose and the path changed. On the Pi we recorded the altered ranges alongside the original scans, which still fed localisation and collision checks. The appearance and range settings define repeatable test conditions. Matching them to particular physical surfaces would require separate measurements. [LiDAR disturbance model](models/simulink/full-mission/field-test/camera/lidar_disturbance.py) · [Scene variants and measured effects](models/simulink/full-mission/field-test/PILLAR-MATRIX.md#scene-disturbance-study)

| Changed observation | Effect in the matched Simulink mission |
| --- | --- |
| Later camera view | The first colour decision moves from 7.2 to 8.6 s. The car passes correctly 12 times and parks. |
| Later camera view and LiDAR detection | The car passes the first pillar before confirming its colour. Clearance there drops from 106 to 12 mm and the car fails to park. |
| Intermittent returns at the first pillar | The car makes 12 correct-side passes and parks, but never confirms the target's colour. Clearance there drops from 106 to 11 mm. |
| Right wall reported 35 mm farther inward | On that straight, median sideways position error shifts 23 mm outward relative to the simulated chassis. The car still parks. |
| Range error varies with scan angle | The car makes 12 correct-side passes and fails to park. |

[Camera and LiDAR delay results](models/simulink/full-mission/field-test/results/pillar-matrix-missions.json) · [Scene disturbance results](models/simulink/full-mission/field-test/results/matrix-scene-disturbances.json) · [MATLAB runner](models/simulink/full-mission/field-test/runPillarMatrix.m)

The Matrix lets us repeat the same observations after a software change and compare decision time, passing side, clearance and recovery. The moving-car test above checks which colour readings reach the actual planner. The closed-loop simulations let us compare approach policies on the same course and under the same reveal conditions.

### Vehicle model and physical validation

When we change a steering or speed policy in Simulink, the comparison depends on how the model responds to those commands. A car that turns too early in the model also sees the next sign from the wrong angle. We aligned commands with Optical Motion Tracking in MATLAB and fitted the forward response with Optimization Toolbox using two recorded drives. Then we tested the fit on one-second windows from eight later drives. We began both models at the same measured rear-axle pose and applied the same recorded commands. At the end of each window, we measured the largest gap between corresponding points on the predicted and measured chassis outlines. That metric captures both position error and the effect of heading error at the corners of the car.

We evaluated 144 one-second navigation windows. We took the median outline error for each drive, then compared the median across the eight drives. It fell from **146 to 56 mm**, with improvement on all eight. For parking windows, the same comparison went from **52 to 122 mm**, so we kept the previous model for departure and parking. We also checked the virtual walls against 245 physical LiDAR sweeps. The median absolute range difference, summarised first per sweep and then across sweeps, was 28 mm. That includes effects from scan timing, registration and simplified field geometry. [Model fit and held-out evaluation](models/simulink/full-mission/field-test/README.md#testing-the-simulated-vehicle-against-a-physical-bend) · [Forecast overlay on the physical car](models/simulink/full-mission/field-test/field-corner.gif) · [Recorded and simulated LiDAR ranges](models/simulink/full-mission/field-test/results/physical-lidar-geometry.json)

### Closed-loop mission simulation

To follow the decisions through a full mission, we connect the vehicle and sensor models to the archived onboard software. Simulink advances the chassis every 10 ms. The next motion increments, LiDAR rays and fisheye image depend on where the car moved. The estimator starts from the known bay pose, fits walls at the scan acquisition time and carries the pose forward to the steering update. The original colour reader examines the rendered camera image where LiDAR has found a pillar. A MATLAB S-Function passes the observations to the archived Python planner, parking logic and motion authorisation. The planner uses the estimated pose and speed. The simulated chassis pose is available to generate sensor observations and score the trajectory. [Vehicle, sensor and controller model](models/simulink/full-mission/field-test/SENSOR-MISSION.md#vehicle-sensors-and-controller) · [Controller bridge](models/simulink/full-mission/mission_bridge.py)

The trajectory scorer checks which side of each pillar the rear axle passed, how close the chassis came and whether the stopped car fits inside the bay. All 20 development courses ended parked, with **198 of 198 correct-side crossings**. We then froze the model and tested 12 further layouts. All 12 parked and all 135 crossings were correct. The smallest simulated body-to-pillar gap in that set was 47 mm. Both sets use a fixed bay and a designated pillar slot on the first straight. Direction, the other pillar placements, colours and sensor conditions vary within that course family. [Scoring code](models/simulink/full-mission/field-test/scoreCourses.py) · [Held-out layouts](models/simulink/full-mission/field-test/sensor-holdout.json) · [Held-out scores](models/simulink/full-mission/field-test/results/held-out-layouts.json)

![Simulated car position, fisheye image and LiDAR scan at the same point in a mission](models/simulink/full-mission/field-test/sensor-mission.png)

The same course let us isolate what happens when the controller loses a source of evidence. We obscured the camera image from 4 to 14 s on a four-pillar mission while leaving LiDAR available. The original timeout rule assumed green for the first red pillar and finished with 9 of 12 correct passes. Changing only the timeout behaviour to wait for a valid colour gave the planner a red confirmation at 14.57 s. It passed correctly 12 times and parked. In a separate run with the camera clear, disabling LiDAR wall corrections let the pose drift until the car contacted the first red pillar. [Matched camera and localisation tests](models/simulink/full-mission/field-test/SENSOR-MISSION.md#full-mission-comparisons)

We also tested whether the car could resume a mission after a temporary loss of permission to move. In a separate Simulink case, we withheld command authorisations for 160 ms. The archived motion process requested braking 50 ms after the first omitted authorisation. When the stream returned, the car resumed, passed the pillar correctly on all three laps and parked. [Authorisation-gap test and trajectory](models/simulink/full-mission/README.md#results)

Finally, we used two recorded LiDAR processing schedules to deliver simulated scans to the wall fitter. The 95th-percentile age of its latest accepted fit was 110 ms with a fixed delay, 510 ms with the recorded encoder-on schedule and 193 ms with the encoder-off schedule. These figures use the simulated wall fitter. A separate set of tests using the WRO card draw extended coverage beyond the fixed-bay course family. On one draw the planner confirmed green at 3.65 s, but the chassis contacted the pillar at 7.39 s while leaving the bay. We kept that layout as a repeatable departure-clearance case. [Recorded scan schedules and card-draw tests](models/simulink/full-mission/field-test/TIMING-AND-LAYOUTS.md)

### Depth sensing and braking reserve

If a pillar comes into view late, stopping before contact may still leave too little room to back up and change sides. We used Simulink to test a lower speed limit while the colour was unknown. The speed calculation reserved distance for observation and command delays as well as braking. In one late-sighting case, it increased the chassis gap at the side decision from **36.0 to 73.7 mm**. The car had room to retreat, passed correctly on three laps and parked. With the shortest tested sighting distance, it held position and left the mission incomplete. [Braking reserve and failure cases](models/simulink/full-mission/envelope/)

On the physical car, Optical Motion Tracking measured median travel from the brake decision to rest of **159 mm at 1.01 m/s** and **202 mm at 1.24 m/s** in the two straight-line full-brake groups. There were two stops per group. These measurements give the scale of the braking term. In the Simulink study the speed cap also reserves travel before braking and applies a separate allowance for the body and sign geometry. [Physical braking tests](docs/testing/drivetrain.md#braking-tests)

We then asked whether the SEN0581 depth sensor could provide a range before LiDAR did. We verified 3,238 frames from six recordings and used the observed USB arrival intervals in Simulink. The depth model casts a 100 × 100 range image and applies the sensor's distance quantisation. Two consecutive fresh frames need to agree on a small cluster above the floor before the estimate can affect speed. The fisheye camera still determines colour.

With LiDAR deliberately delayed in Simulink, a qualified depth estimate arrived at 6.75 s. The speed cap first applied at 7.20 s, **100 ms earlier** than with LiDAR alone. Both simulated cars passed all 12 pillars correctly and parked, with about 101 mm minimum clearance at the first pillar. Making all the depth pixels invalid reproduced the LiDAR-only trajectory exactly. The mounted sensor also delivered frames continuously during the stationary USB check. [Depth model, recorded data and comparisons](models/simulink/full-mission/field-test/DEPTH-RESERVE.md) · [Stationary sensor check](#measuring-the-height-of-a-sign)

![Recorded and modelled depth returns alongside the two simulated speed requests for the same approach](models/simulink/full-mission/field-test/depth-reserve.png)

### LiDAR timestamps and the steering pose

A LiDAR sweep takes time to collect. By the time a wall fit is available, the car has already moved. Our estimator uses OTOS, the floor odometry sensor, to advance the fitted pose to the moment the car steers. Giving a fit a timestamp 34 ms too late omits about 24 mm of motion at 0.70 m/s. That made the midpoint of beam acquisition a better point to test as the start of propagation.

We replayed four physical missions in Simulink. Both timestamp conventions used the same accepted wall fits, fit delivery times and OTOS measurements. We could reconstruct both at 12,039 of 12,196 steering updates and scored them against the same qualified Optical Motion Tracking frames. The four per-run median position disagreements went from **20.4–23.3 mm to 7.5–11.0 mm** using the midpoint. All four still improved when we shifted the optical timing by 10 ms in either direction. A separate test in the production estimator on the Pi supported retaining the beam midpoint for later field builds. [Paired timing replay and Pi comparison](models/simulink/localization-timing/)

![Position disagreement against Optical Motion Tracking for the original timestamp and beam midpoint, including sensitivity to clock alignment](models/simulink/localization-timing/localization-comparison.png)

The new timestamp fixes one source of pose error. In one run, the published pose still disagreed with Optical Motion Tracking after an OTOS warning, even though the available wall fits remained close to the optical reference. That interval showed why we also need to check the odometry used between wall fits. [Odometry warning interval](models/simulink/localization-timing/)

### LiDAR correction age under load

A scan can arrive on time and still wait too long to become a usable position correction. For steering, we measure the age of the latest accepted fit from the beam midpoint. The lap controller asks to coast at 200 ms and to brake at 300 ms. A separate watchdog checks the age of the safety data and expires at 60 ms.

To find where the delay occurred, we made two passes on the same fixed test course with recording and extra image and depth processing active. We disabled encoder acquisition and encoder velocity processing for the second drive. OTOS supplied speed and steering feedback in both. Scans still arrived about every 67 ms, but the 95th-percentile wait from arrival to submission for fitting fell from **85 to 13 ms**. At steering, the 95th-percentile age of the accepted fit fell from **228 to 143 ms**. Recorded lap coast requests fell from 389 to zero. Both drives parked and each recorded a watchdog expiry at a different stage. This sequential comparison points to a delay after scan receipt under the tested workload. We kept encoder acquisition off in that configuration. [Run settings and timing breakdown](models/simulink/mission-timing/)

Simulink reproduced the recorded coast requests on the lap updates that had correction-age data. Making each correction appear 34 ms younger reduced the number of updates above the coast threshold from 389 to 134 in the encoder-on replay. In a separate comparison we added 100 ms to correction age while keeping the watchdog input fixed. These comparisons isolate the effect of correction age on the commands issued along a recorded drive. A different command on the car can change the next pose and sensor observations. [Threshold replay and model](models/simulink/mission-timing/)

### Parking launch, stopping and reverse geometry

Parking requires us to get the car moving promptly and then control it at low speed. In MATLAB we estimated that the approach ramp needed about 13.5% motor duty before the car moved. Starting the ramp at about 10.3% kept the starting command below that estimate while spending less time at duty levels that produced no motion. In two matched physical comparisons the time to the first 5 mm of travel fell from **632 to 161 ms** and from **531 to 168 ms**. In a later 12-cycle test we verified that the preload reached the motor on the first PWM update. [Launch fit, measured motion and applied PWM](models/simulink/parking-launch/)

Once the car is moving, the lane controller must follow a falling speed limit into the stop. In Simulink we replayed the same recorded speed limits through the archived Python controller and a version that starts slowing down based on the fitted motor response. Across three assumptions about the response at zero duty, the 95th-percentile speed error near the end fell from **0.089 m/s to 0.013–0.021 m/s**. The estimate of physical braking distance remained sensitive to the timing of the optical positions. [Lane-control comparison and braking measurements](models/simulink/parking-control/)

The field comparison used the model-based controller for forward Drive/Brake. Both drives on the fixed west-bay test course completed three laps and parked on the first final turn. At a request of 0.90 m/s, onboard median speeds were 0.645 and 0.639 m/s. The controller reached its 40% duty ceiling on about 99% of samples at that request. The field test shows where the controller reached the configured limit. The reduction in speed error above comes from the matched Simulink comparison. [Controller choice and applied duty](docs/testing/drivetrain.md#competition-speed-feedforward) · [Field run settings](src/competition/field-results.json)

For the reverse turn, we wanted a better estimate of where the chassis would end up. We compared the earlier symmetric arc with a forecast that uses separate effective radii and signed endpoint offsets. Both started from the same onboard pose before reversing. Across nine later turns with qualified optical tracking, the median endpoint disagreement fell from **17.66 to 7.46 mm**, with improvement in eight of the nine turns. [Reverse-arc model and field validation](models/simulink/parking-arc/mission-transfer/)

### Reproducing the work

The MATLAB Project includes the editable Simulink model, the saved input cases and the recorded measurements used for verification. It keeps the vehicle response, stopping reserve and connection to the competition controller visible in the block diagram. The runner records the command the planner authorises, the command applied to the car, and the observations available when it steers. The saved examples can also be read in a browser, and the local layout editor can send a newly drawn course to Simulink. [Download the MATLAB Project](models/simulink/Carltron-Matrix-MATLAB-Project.zip) · [Open the Simulink model](models/simulink/full-mission/field-test/results/carltron_sensor_mission.slx) · [Run a layout from the browser](models/simulink/full-mission/field-test/LOCAL-LAYOUT.md)

In MATLAB R2026b we regenerated both policies on all six matched missions and checked the visibility cases, which gave four holds and two passes followed by parking. The same command audited the five saved moving-car drives against their optical and camera records. A separate native run reproduced the localisation and reverse-turn summaries, including the optical clock shifts used in the sensitivity checks. [Run the mission and field audits](models/simulink/REPRODUCE.md#regenerate-the-result-in-matlab) · [Mission results](models/simulink/native-award-checks.json) · [Localisation and reverse-turn run record](models/simulink/native-field-transfer.json)

| What to reproduce | Evidence | Procedure |
| --- | --- | --- |
| Recalculate the nine Matrix gate crossings and check the physical-sign prediction | [Saved prediction, field traces and model](models/simulink/layout-08/Layout-08-reader-kit.zip) | Follow the archive README to run the two MATLAB checks or rebuild the first-approach model. |
| Compare the two passing policies on the same simulated course | [Frozen cases](models/simulink/full-mission/field-test/results/sightline-frozen-fixtures.json) · [Decision and trajectory scores](models/simulink/full-mission/field-test/results/sightline-requirements-ledger.csv) | [Run the paired mission](models/simulink/REPRODUCE.md#run-the-paired-simulink-mission) |
| Check which colour readings the moving car used and where it passed | [Recorded Pi build, reader source and test recipe](models/simulink/full-mission/field-test/onboard/README.md) · [Timestamped observations and axle positions](models/simulink/full-mission/field-test/results/moving-transfer/) | [Verify the moving drive in MATLAB](models/simulink/REPRODUCE.md#verify-the-moving-car-result) |
| Recheck the physical LiDAR timing and parking launch decisions | [LiDAR timing comparison](models/simulink/localization-timing/) · [Measured launch response](models/simulink/parking-launch/launch/) | [Replay the recorded studies](models/simulink/REPRODUCE.md#reproduce-the-other-recorded-studies) |

#### MathWorks product feedback

While replaying parking commands at a fixed step size, we found that a command transition close to a solver tick could reach the controller one step later than intended. In an early comparison, that changed the predicted clearance by up to 3.6 mm. We moved the transitions between solver ticks and checked which sample the controller received at every step. A **From Workspace** diagnostic that showed the selected sample and its time offset from the solver tick would have made the discrepancy easier to find. [Command timing and sample checks](models/simulink/parking-control/runtime-comparison/src/runProductionLaneComparison.m)

Team Carltron developed the competition software, designed the modelling approach and ran the testing campaigns. We used coding agents to help build the Simulink models, develop verification tools and prepare reports.

## 10. International course integration

A successful parking test starts from a known approach. In a complete run the car has to create that approach for itself. Its bay departure determines how it joins the first lane, and its speed and position after the last lap determine which reverse paths remain possible. We timed each handoff on the motor-command clock. That let us find where two missions diverged even when both eventually reported *parked*.

The two challenges called for different comparisons. In Open, a different starting position changes which wall extensions the car can see at startup. We varied the starts and corridor widths to check that the same method could discover the layout as the car drove. In Obstacle, we wanted to isolate the effect of changes to departure and parking, so we repeated the physical course and compared the time spent in each part of the run.

| Test | What the car or controller had to do |
| --- | --- |
| [Open field qualification](#open-field-qualification) | Finish all 64 planned placements across six physical barrier arrangements and both directions. |
| [Surprise Rule field qualification](#surprise-rule-field-qualification) | Exercise short and tall signs of both colours, both travel directions and two positions of the parking bay. |
| [Obstacle from the button to the bay](#obstacle-from-the-button-to-the-bay) | Identify the mode and direction, find seven physical signs including a 50 mm surprise sign, complete three laps and parallel-park. |
| [Live-sign field campaign](#6-open-and-obstacle-validation) | The car found the physical signs and chose its passing sides on board. It completed three laps and parked in 103 of 105 trials. |
| [Open Challenge with the larger physical island](#three-open-laps-around-the-14-m-island) | The car completed three laps and confirmed rest in 16.97 s in one drive. In a separate 18.31 s drive, floor odometry carried the estimate through a rejected LiDAR fit. |
| [Matched west-bay trials](#timing-on-the-moving-car) | The current car localised on board, drove the same test course twice and parallel-parked. The second drive added colour and depth processing. |
| [Run 2225a](#three-passes-and-a-first-attempt-park) | The car found its starting pose onboard and parallel-parked with known sign positions and virtual bay edges. Two cameras independently measured the stopped pose. |
| [Full-run parking handoff](#full-run-validation) | After three laps, the car brakes in the lane and uses its stopped pose to plan the reverse entry. The physical-sign rehearsals show the sequence with real signs and bay dividers. |
| [Open Challenge recovery](#open-challenge-motion-fallback-and-recovery) | With floor translation excluded, the car used LiDAR and gyro motion. A rejected wall fit in the second run triggered a brake followed by recovery. |
| [Startup replay](#isolating-the-bay-geometry) and [late-sign simulation](#leaving-room-for-the-front-of-the-car) | Replay added bay-panel returns to the same recorded beams. Simulation changed the time of a sign observation and checked the resulting route and clearance. |

The archived v98 package also passed ten startup, obstacle and estimator checks and fourteen parking simulation checks. These exercise missed lane stops, loss of a fresh sample and stalled reverse arcs. Our repeated parking trials measured the complete manoeuvre on the mat. [Standalone parking trials](#recorded-bay-test-outcomes)

### Open field qualification

Different wall extensions make the first lap harder in different places. A wall alongside the starting box can be measured at rest, while an extension on the opposite side may stay hidden until the car rounds a corner. We built six physical barrier arrangements that cover the combinations of 0.60 m and 1.00 m corridors up to rotation. Across those arrangements we chose 64 starts, covering both directions and the applicable inner, middle and outer starting rows. The car reads its direction from LiDAR at the physical start, then checks the other corridors as they come into view. [Layout discovery and lane selection](#open-challenge-corridor)

| Inner barrier | Positions finished | Three-lap time from the physical start |
| --- | ---: | ---: |
| 1.0 × 1.0 m, centred | 6 of 6 | 15.49–15.98 s |
| 1.0 × 1.4 m, one narrow corridor | 20 of 20 | 17.03–18.83 s |
| 1.0 × 1.8 m, opposite narrow corridors | 8 of 8 | 18.59–21.25 s |
| 1.4 × 1.4 m, adjacent narrow corridors | 16 of 16 | 18.67–19.49 s |
| 1.4 × 1.8 m, three narrow corridors | 12 of 12 | 20.11–20.46 s |
| 1.8 × 1.8 m, all narrow corridors | 2 of 2 | 21.93–21.99 s |

All 64 planned placements recorded a finish over the course of development. The ledger preserves stops and retries. The final six used the same identified Open build and confirmed the correct direction and all four corridor widths on each start. They finished with a median of 15.79 s and no unplanned braking or localisation coasts. In the 20-start mixed-width block, all 80 first-lap corridor decisions were ready before the point where the route committed to a lane. Six runs braked during the race and recovered to finish. Those events let us trace how a suspect floor-odometry reading passes from the motion controller to the estimator. [Run-by-run results, build fingerprint and offline check](docs/testing/current-field-results.md#open-placement-campaign)

### Obstacle from the button to the bay

On the seven-sign clockwise course, the car starts between the physical parking dividers. We start the sign worker and its cameras before the ready signal, so the Pi can process the first fresh observations while LiDAR determines the mode, direction and start pose. We also shortened the initial brake release. With these changes, the first measured movement came at about 1.14 s from the accepted start, compared with 2.06 s in the preceding run. [Layout and launch timing](docs/testing/current-field-results.md#clockwise-obstacle-repeats)

In both repeats of the parking revision, the detector reported the west-side sign as green and 50 mm tall. Its height reverses the passing rule, so the planner locked the inner lane for a right-side pass. The car completed three laps on each run. After braking in the lane, it made a single reverse staging move and then the final reverse turn. From the physical input to confirmed parking, the two runs took **28.24 s and 28.29 s**. The parking sequence saved 0.7–1.0 s from the onset of the lane slowdown compared with the preceding revision on the same layout. [Short-sign decision and parking timings](docs/testing/current-field-results.md#clockwise-obstacle-repeats)

### Surprise Rule field qualification

The 105-run campaign established the car's ability to find physical signs and choose a route over repeated full drives. For the International Final, the Surprise Rule adds a decision: a sign can look red but still require a left-side pass because its height identifies it as originally green. We varied both sign heights and both visible colours, drove in both directions and placed the parking bay on two different sides of the mat. The campaign recorded **32 three-lap finishes with parking across 11 layouts**. [Field layouts and outcomes](docs/testing/b53/#full-obstacle-field-campaign)

We then ran eight layouts in both directions with the same Candidate 53 software and calibration. The car completed three laps and parked on **15 of the 16 first starts**. On the remaining start, we stopped the car during an observation hold on Layout 11 counterclockwise. The Candidate 55 retry completed the same layout and direction. Across the 16 completed drives, we reconstructed **288 sign crossings from the onboard rear-axle estimates**. Every crossing was on the side required by the layout card, with 267 on Candidate 53 and 21 on the Candidate 55 retry. [Run-by-run results and path reconstruction](docs/testing/planned-obstacle/)

We also checked the selected gates in the fixed-build block. All 15 decisions at modified signs and all 74 at standard signs matched the required side. On Layout 07, for example, the 50 mm red sign required a left-side pass in both directions. The car locked the lane 40 cm from the outer wall clockwise and 80 cm counterclockwise. On a separate eight-sign course, Optical Motion Tracking confirmed all 24 crossings on the required side. Placing the body outline at the 224 recorded poses gave a minimum sampled sign gap of about **41 mm**. [Passing-side audit](docs/testing/b53/#modified-sign-decisions) · [Optical clearance check](docs/testing/field-evidence/#physical-passing-sides)

![Eight Obstacle layouts with the sign positions, bay position, and Candidate 53 times by direction](docs/figures/b53-layout-campaign.png)

*The cards show the physical arrangements we used for the same-build block. The highlighted signs are 50 or 150 mm tall. Each displayed time runs from the physical button to the onboard parked confirmation.*

Four clockwise drives recovered from a LiDAR hard brake during the join out of the bay and finished. On Layout 11 counterclockwise, the observation hold occurred because two observations placed the same short sign in different rows. Candidate 55 resolved that ambiguity on the repeat by checking where the green colour was centred and where depth returns passed through the competing position. It selected the 40 cm seat **1.68 s before the required lane lock** and confirmed parked at **38.67 s**, with the physical bay dividers in place. On Layout 03 clockwise it made the corresponding decision and confirmed parked at **34.99 s**. We checked the required passing sides in the footage. The field markers gave video-based estimates of **about 47 mm to the nearest sign and 86 mm to the nearest wall** at the closest observed points. [Paired short-sign field records](docs/testing/combined-field-release.md#resolving-one-short-sign-assigned-to-two-positions) · [Video review](docs/testing/field-evidence/#candidate-55-video-review)

To check where the car drove after choosing a lane, we reconstructed its path from the logged rear-axle estimates. Both runs passed seven signs on each of three laps. In the reconstruction, **all 42 crossings** were on the required side. The modified sign appears green in both runs. Its reduced height identifies it as originally red, so the path passes it on the right in each direction of travel. [Pose samples, layout geometry and per-sign results](docs/testing/field-evidence/#candidate-55-video-review)

![Logged rear-axle routes on the two seven-sign layouts, with the modified signs circled](docs/figures/candidate55-logged-routes.png)

*The paths show the onboard rear-axle estimates from navigation handoff through the final lane stop. The squares show each sign's visible colour. The parking manoeuvre follows the part shown here.*

#### Time available for a passing decision

The planner has to know which side to pass before it commits to the lane. In all 15 checked modified-sign cases, the observation with the matching height and visible colour arrived before the planner locked that gate. The shortest interval was **1.03 s** and the median was **1.94 s**. We use both timestamps because observation and commitment are different events in the route planner.

We also checked the logs from the same qualification build at the motor controller. Across **67,108 sampled powered commands**, the control loop still had at least **34.28 ms** before the command's authority expired. Separately, **34,031 recorded nonzero-duty motor updates** took at most **33.1 ms** from local submission to software completion, with 95% within **2.86 ms**. Those timings show how much time is spent issuing motor updates while the rest of the Pi processes the field. [Timing definitions and verification](docs/testing/b53/#decision-and-motor-timing)

### From bay departure to parked

Our first west-bay comparison exposed how much depends on the first transition. At a 0.70 m/s route setting the car had to leave the virtual bay, join a lane 800 mm in from the outer wall, make three gate passes around a layout of virtual signs and return to parallel-park. We started the clock at the first enabled drive command above 0.10 m/s and recorded a separate time when navigation took over. A slow departure and a slow lap would otherwise look the same in the total.

| Trial in recording order | Bay departure | Navigation handoff to parking brake | First drive command to parked |
| --- | --- | ---: | ---: |
| 39694 · aborted | Stopped in the alignment hold. We ended the trial there. | — | — |
| b569d · unassisted | Entered navigation after 6.42 s | 33.02 s | 46.78 s |
| 7ffd2 · assisted | Entered navigation after 21.22 s, following a manual nudge | 32.95 s | 60.39 s |

Both completed runs made the three passes in almost the same driving time. In the assisted run the car waited 14.72 s at the lane-alignment check. The accepted lateral band ended at Y = 830 mm. Camera 2 put the axle at a median Y of 830.5 mm across 138 frames during the hold. The onboard estimate stayed near 832 mm with a heading around −10.3°, also just outside the ±10° heading limit. A small physical change at the handoff accounted for much more elapsed time than the difference between the two navigation intervals.

![Rear-axle position at the lane boundary and measured navigation speeds for the two bay-departure drives](docs/figures/integrated-bay-departures.png)

*The independent departure (b569d) and the assisted departure (7ffd2) reached the same applied duty ceiling of 33.344%. The lower panels align them at the handoff to navigation. Trial 39694 stopped before that handoff and therefore has no navigation trace.*

The speed trace exposed another problem with interpreting the total time. Both drives peaked at **33.344% applied forward duty**. We had changed a command-line limit in one speed controller while the active Drive/Brake lane controller kept its own ceiling. These trials therefore never exercised 40% applied duty. For the parked result we used ten settled Camera 2 frames per finish. The axle ended **8.0 and 11.5 mm** from target. Recording what reached the motor and what the field cameras saw let us distinguish the departure delay, the unchanged speed limit and the final parking accuracy. [Event times, optical positions and calculation](docs/testing/REPRODUCING.md#checking-the-integrated-bay-departures)

### Timing on the moving car

Once the car could drive from bay to bay, we wanted to know how much processing time was left for additional perception while it was steering. We used the same west-bay route in both drives to isolate the change in workload. In both runs the car localised on board and used the 60 ms command watchdog. For the second drive we added workers processing recorded colour images at 37.5 frames/s and depth inputs at 25 pairs/s. [Competition build and test settings](src/competition/)

| Observed on the car | Onboard workload | With image and depth workers |
| --- | ---: | ---: |
| Three laps | 31.30 s | 31.37 s |
| Full mission to parked | 46.24 s | 47.01 s |
| Sampled navigation-plan age, 95th percentile / maximum | 20.1 / 27.7 ms | 21.2 / 30.1 ms |
| LiDAR receipt to applied correction, 95th percentile / maximum | 25.7 / 27.6 ms | 30.3 / 40.1 ms |
| Maximum age at steering of the last usable wall match, timed from its sweep midpoint | 133.2 ms | 138.2 ms |
| Command watchdog expiries | 0 | 0 |

Both drives parked on the first final turn. Even the oldest accepted sweep in the loaded run left 61.8 ms before the 200 ms coast threshold. At a 0.90 m/s request, the speed controller reached its 40% duty ceiling on 1,770 of 1,794 samples in the first drive and 1,781 of 1,803 in the second. Median estimated speed at that request was 0.645 and 0.639 m/s. Holding the route and speed request fixed let us measure the timing cost of processing recorded colour and depth inputs while the car drove and parked. [Settings and measured distributions](src/competition/field-results.json)

#### Timing with full recording

The heavier recording setup exposed pauses. In the earlier full-recording drive `a0f5a`, the Pi saved onboard images and raw sensor measurements while the two field cameras observed the run. The Pi also processed saved colour and depth images to add load. The car completed three laps and parked on its first final turn in **50.39 s**. During the laps it recovered from five stops triggered by localisation and one triggered when a motion command expired.

| Lap timing | Full-recording drive, 95th percentile / worst | Motor-inhibited replay of the same tape, 95th percentile / worst |
| --- | ---: | ---: |
| Sampled plan age | 282.6 / 567.6 ms | 47.6 / 77.1 ms |
| LiDAR map age at steering | 227.6 / 297.3 ms | 139.7 / 224.3 ms |

We replayed the recorded inputs with the motor disabled and the same added processing load. The live camera saw a stationary scene, and the external tracking service and field timing observer were off. The controller requested coasting on three cycles and logged no braking or watchdog expiries during the replayed laps. [Brake episodes and timing distributions](docs/testing/data/field-recording-load-2026-11-22.json)

### Three passes and a first-attempt park

To see what happened between a steering decision and a measured finish, we instrumented run 2225a from the west bay counterclockwise. The car established its starting pose onboard and followed four sign positions and colours entered in advance, with the bay edges represented in software. The current-motor car navigated from floor odometry and LiDAR. The external cameras could veto motion and recorded the axle independently for comparison after the stop. This arrangement let us follow a single mission from its first drive request to its settled pose.

| Run 2225a | Elapsed from first authorised nonzero drive request |
| --- | ---: |
| Handoff from west bay to navigation | 6.78 s |
| Lap-count gate crossings, one per lap | 16.29, 26.19 and 36.00 s |
| Brake requested for the lane stop | 37.70 s |
| Reverse entry begins | 37.91 s |
| Parked, first final turn, zero recorded parking faults | **44.65 s** |

The motion process ran 4,325 control cycles with valid commands. The oldest command was **41.4 ms** old at the output, within its **60 ms** deadline. At 10.91 s the car had travelled 126 mm since its last usable correction from the walls. A new sweep had arrived, but it took 80.8 ms from receipt until its correction was applied. The controller lowered the speed request to 0.35 m/s for one cycle and let the car coast. Speed fell from 0.686 to 0.450 m/s and recovered past 0.60 m/s about 0.35 s after the limit first applied. The navigation log shows no braking during that dip.

![Measured speed, command age and the short LiDAR-related speed limit during field run 2225a](docs/figures/field-2225a.png)

*Run 2225a. The upper trace follows the drive from departure to parked. The middle trace compares the age of each command with its expiry limit. The lower trace expands the speed dip at 10.91 s.*

After the brake command on the final turn, the floor sensor's gyroscope recorded another 4.9° of rotation. Using eight frames from each camera after the car stopped, we found the axle **4.4 mm** from target in Camera 2 and **27.3 mm** away in Camera 1. The two estimates differed by about 23 mm, mainly along the field’s Y axis. Placing the body outline at either estimate left it inside the open edge of the virtual bay. The onboard log retained all 1,760 frames, 7,192 OTOS samples and 769 LiDAR sweeps, with no drops reported. [Field configuration, controller source and offline calculation](docs/testing/field-2225a/)

### Full-run validation

After the third lap, navigation brings the car to a stop alongside the bay. The parking controller uses the measured position and heading at rest to choose a reverse entry. Repeating the full drive on the same six-sign course showed where we could shorten the approach while retaining the stop and clearance checks developed in the parking trials. [Recorded lap and parking events](docs/testing/data/obstacle-field-completions.json)

### Physical signs and bay dividers

We used the physical bay dividers to check the handoff from the third-lap stop to the reverse entry. On both drives, the car estimated its motion and controlled steering, braking and parking on board. In the walkthrough, a recorded depth frame shows why the short red sign requires a left pass. The timing comparison below measures the parking handoff. The [live-sign campaign](#6-open-and-obstacle-validation) records automatic startup and passing decisions. [Film and sensor evidence](video/#obstacle-film-and-sensor-evidence)

| Selected clockwise runs with dividers | First drive command to confirmed park | Lane stop to parked | Final turn attempts |
| --- | ---: | ---: | ---: |
| `a1616` | 37.48 s | 5.88 s | 1 |
| `8eb24` | 40.09 s | 8.60 s | 1 |

The car completed four observation holds and three laps in each run. In `8eb24` the first pull-forward command logged a pose 13.6 mm to the side of the staging target. The controller allows a short straight trim only within 12 mm of lateral error. A direct reverse connector reconstructed from that pose exceeds the controller's 3.0 m⁻¹ curvature limit. The car moved forward to create space, then reversed to a staging pose from which it could complete the final turn. The [parking trace](#parking-sequence-and-handoffs) shows where that extra time went. [Recorded pose, reconstruction and archive hashes](docs/testing/data/obstacle-physical-rehearsals-2026-11-24.json)

### Live height and colour during driving

We drove a separate fixed eight-sign course to check the joint detector. We started each trial with an empty sign map. The course included both colours at both 50 and 150 mm, so the car had to associate four modified signs with their slots and apply the reverse-colour rule. The planner selected the required side on **all 48 passes across two three-lap trials**. Optical Motion Tracking verified **24 of 24 correct-side crossings** in the second trial. Interpolating the measured rear-axle path at each sign line gave a smallest absolute lateral offset of 165 mm. That measures which side the axle took. [Optical samples, crossing brackets and checker](docs/testing/field-evidence/#physical-passing-sides)

### Three Open laps around the 1.4 m island

We wanted the car to carry speed around the larger island and still finish within the starting straight. For these trials we set a 0.50 m corner radius and installed a physical 1.4 m island. We timed the three lap gates on the Pi and ended the clock when the car confirmed rest. Camera 2 independently estimated the gaps between the body and the walls on laps two and three.

| Field drive | Speed request | Lap intervals | From first moving command to rest | Estimated minimum body gap to island |
| --- | ---: | --- | ---: | ---: |
| `f0d92`, gyro and LiDAR | 1.35 m/s | 5.84 / 5.29 / 5.45 s | 16.97 s | 62 mm |
| `ba288`, floor odometry and LiDAR | 1.24 m/s | 6.49 / 5.68 / 5.78 s | 18.31 s | 47 mm |

In the second drive a corner scan produced a wall fit just above the error limit. The car rejected the fit and used qualified floor odometry for six fast steering updates until the next usable wall reference. The car continued through the bend and confirmed rest after the third lap. [Event timestamps and optical measurements](docs/testing/data/open-physical-trials.json)

The Open film run `fdd7e` started on the right straight. Eight stationary onboard LiDAR sweeps located the rear axle at about (2475, 1220) mm with a heading of −90.2°. At a 1.24 m/s speed request, the three gate crossings came at 6.29, 12.07 and 17.95 s after the first authorised moving command. The controller confirmed the stop inside the starting section at **18.30 s**. The walkthrough shows how the recorded wall returns inform lane choice in the Open planner. [Film and recorded observations](video/#open-film-and-wall-evidence)

### Why the command has a deadline

A steady output rate only tells us how often the motor writer runs. We also need to know whether the command it reads is still authorised. In run 2cf37 the motion loop kept ticking about every 10 ms while command publication paused for 105 ms. The last command had already used about 26 ms of its 60 ms lifetime when it arrived. The car braked on lap three. Two whole-run replays parked without reproducing the interruption. We therefore kept the moving-car traces when comparing command timing and used replay to check the response when we supplied a delayed command.

In the next moving comparison, b5c4d, three navigation brakes followed expired commands. We also moved the car by hand during departure and during a lane-stop hold. The traces raised two separate questions. Could the next command reach the writer in time? And once braked, could the car recognise that it really had stopped? We kept the expiry limit, prepared the next packet outside the shared lock and placed the motion process and publisher on CPU 3.

For the second question, we added a check on displacement under continuous braking when the velocity reading remains biased. On replay it confirmed rest after 0.270 s of the recorded braked positions. Adding 20 mm/s of creep or leaving gaps in the samples prevented confirmation throughout the 1.5 s interval. In the physical run 2225a the ordinary velocity check passed after 0.21 s, so the new check never intervened. The moving trace shows the command margin under recording load. The response to biased velocity comes from replay. [Packet handoff and expiry](docs/testing/field-2225a/source/motion_process.py#L28) · [Braked displacement check](docs/testing/field-2225a/source/competition_parking.py#L299)

### Qualifying the pose at startup

The first steering decision depends on knowing the challenge, the direction of travel and where the car has been placed. The startup classifier uses stationary LiDAR sweeps to fit the outer side and end walls. The walls fix the car's position and which way it faces, while the bay panels identify the Obstacle configuration. In the physical live-sign campaign the classifier selected Obstacle mode and the direction on all 105 starts. We also tested the current classifier with generated LiDAR sweeps. Across 32 Open placements, the classifier selected the expected direction and found both coordinates within 35 mm. The four Obstacle cases checked mode, bay presence and position, with tolerances of 50 mm across one axis and 45 mm across the other. [Physical startup results](docs/testing/data/physical-start-campaign.json) · [Packaged startup tests](src/competition/src/tests/competition_international_simulation.py)

#### Isolating the bay geometry

To isolate the effect of the bay-end panels on startup classification, we replayed 75 stationary LiDAR sweeps from a west-bay trial. The two panels were removed to leave room for the rear Optical Motion Tracking marker. Neither expected panel position had a median return count above zero. The original sweeps classified the bay in **0 of 66** overlapping ten-sweep windows. We then cast rays against the two missing panels along the original beam directions, retaining the nearer of the measured and simulated return for each beam. That single change produced the counterclockwise Obstacle bay classification in **66 of 66** of the same windows. Each window uses most of the previous window's sweeps, so the result isolates the missing geometry in one recorded start. [Window data and reproduction](docs/testing/REPRODUCING.md#checking-the-late-sign-and-bay-start-comparisons)

We also used the recording to check that the automatic start classifier waits for stationary evidence. The earlier candidate kept counting scans after the recorded car began to move. It selected Open 2.33 s into that motion, when the displayed speed was 0.106 m/s. These were offline replays with propulsion disabled. The revised classifier saves the pose where the car is waiting to start. It compares both the pose when a scan was measured and the newest floor-odometry pose with that saved start. Movement beyond 3 mm or 1°, stale odometry, or a tracking fault discards the accumulated evidence. On the original tape it kept waiting. In the panel intervention it locked the bay after 0.60 s of usable scans. [Stationary qualification and reset](models/simulink/full-mission/runtime/src/prod/robot_core/perception.py#L7481-L7506) · [Recorded startup results](docs/testing/data/route-and-startup-checks.json)

#### Recovering a qualified pose

At low speed the car can be physically at rest while the estimator is still correcting its map position. Treating that correction as wheel motion would corrupt the speed feedback just when we need to know whether it is safe to reverse. We keep a separate speed estimate and apply each accepted wall fit at its sweep midpoint in the pose history. In the parking estimator a single fit can shift either map coordinate by up to 2 mm. A recent agreeing fit can raise the limit to 5 mm. We spread the shift over 55 ms. [Comparison of position correction limits](docs/testing/parking-translation.md)

We replayed OTOS and LiDAR data from one parking run at the original rate and checked that the program held the brake until the position estimate passed its startup checks. We then marked the floor sensor’s distance measurements unreliable for 0.60 s. During the gap the estimator could use the gyroscope and LiDAR, and it returned to its normal estimate after the floor readings recovered. If all motion and field references are lost together, the car has to stop until it can establish a reliable position and heading again.

#### Open Challenge motion fallback and recovery

We tested the same principle at driving speed in a later Open Challenge development build. We used Optical Motion Tracking to set the stationary starting pose, then supplied only onboard LiDAR ranges and gyroscope readings for the moving estimate. This let us see whether the car could steer and regulate speed through a full run with floor translation excluded. With a 1.40 m/s request, run `abcbf` completed three laps and reached confirmed rest. All 1,764 propulsion ticks used the LiDAR-and-gyroscope speed estimate, which peaked at 1.424 m/s. The oldest accepted LiDAR sweep used at steering was 150.9 ms old. The whole run took 21.96 s from the start trigger, including startup. From the first planner request above 0.20 m/s it took 18.11 s.

On the tighter line in run `92304`, the measured LiDAR points were too far from the fitted walls for the estimator to accept the result. The position uncertainty then crossed its limit and the motion process braked. The next fit passed 66 ms later. The trace shows 0.43 s between the first applied brake and the return to propulsion after the updated pose qualified. The car completed all three laps and stopped in the finishing section. The brake came from localisation, while the command watchdog stayed active throughout. Both rehearsals used a physical 1 m island and a route planned around a 1.4 m modelled island. [Timing, configuration and source records](docs/testing/data/open-lidar-gyro-2026-11-24.json)

### Checking the Open route against the body outline

For the first integration route we kept the rear axle in an outer lane and used fixed corner waypoints. A clear axle path can still take the nose across an inner corner. We rotated the car's outline to match its heading at every sampled pose on each planned loop. We then found the two closest points on that outline and the 2 × 2 m island, counting contact or overlap as zero clearance. At the outer boundary we measured the gap from the nearest part of the body to a wall.

| Planned loop | Sampled poses | Minimum body-to-island gap | Minimum outer wall gap |
| --- | ---: | ---: | ---: |
| Clockwise | 274 | 123.9 mm | 167.4 mm |
| Counterclockwise | 273 | 123.9 mm | 167.4 mm |

![The v98 clockwise Open route with the nearest points of the rotated body outline and island at the limiting sampled pose](docs/figures/v98-open-clearance.svg)

*The red segment measures directly from the inner island corner to the body outline at the limiting sampled pose.*

These values describe the sampled plan. The same export gives a lower bound of 46.4 mm if an axis-aligned rectangle is put around the body at every pose. That rectangle includes empty space towards the island corner, which explains the smaller value. The [width-adaptive Open tests](docs/testing/open-layout-matching.md#recorded-route-changes) show trajectories from the width-adaptive controller. [Route samples and calculation](docs/testing/REPRODUCING.md#checking-the-v98-open-route)

### Choosing when to slow for parking

Our first clockwise parking rehearsals showed why a successful park can still be worth investigating. We drove the physical car on an empty field with six virtual signs supplied to the planner. In run `e022c`, the parking speed limit remembered the lowest speed requested around the last bend. That kept the target low even as the car straightened. It fell below 0.45 m/s while the car was still turning, roughly a metre of estimated travel before the lane stop.

We changed the approach to use the remaining route distance to decide when to slow. The revised approach lets the car carry speed out of the bend while reserving braking distance and a short final segment at low speed. To see whether that was what the car actually did, we measured from the first logged parking-approach request below 0.45 m/s to the first lane-stop command. We also checked the onboard speed when the brake was requested.

| Clockwise rehearsal | Time from low-speed request to lane stop | Speed at lane brake |
| --- | ---: | ---: |
| `e022c` · previous approach | 3.26 s | 0.149 m/s |
| `f42a1` · distance-based approach | 1.08 s | 0.150 m/s |
| `439c6` · distance-based approach, revised corner speeds | 1.04 s | 0.150 m/s |

All three drives parked on the first final turn. The later slowdown and low speed at the lane brake carried over to the third run. The [event samples](docs/testing/clockwise-parking-approach.csv) give the planner and command timestamps on the same Pi clock, the onboard brake speed and the hashes of the source records.

## 11. Chassis assembly

We build the car in the order in which we can still inspect each moving joint. With the shell and tower off, we can turn the rear gears through a full revolution and move the steering linkage by hand. We then fit the battery carrier and mainboard between the axles and install the tower above the front steering. A linkage that moved freely on the bare chassis can still touch the tower at full lock, so we repeat that check on the assembled car.

Before dismantling a mount, identify the calibration that belongs to it. Changing the servo link can shift straight-ahead steering. Moving the floor sensor changes how far it travels relative to the rear axle in a turn. Rotating the camera changes which ring pixels correspond to a LiDAR bearing. The checks below follow those mechanical relationships through reassembly.

![Team Carltron's printed frame and bodywork alongside the rims, steering knuckles, fan carrier and differential centre gear](docs/figures/printed-parts.jpg)

*Below the main frame are the two steering knuckles and their transverse link. The purple part in the shell opening is the centre gear that holds the twelve differential balls.*

Use the [vehicle bill of materials](#vehicle-bill-of-materials) to identify the parts for each assembly and the [mechanical downloads](models/) for the fabricated pieces. Check the fit of the [rear motor and bearing supports](models/#rear-mounts-and-cooling) before fixing the pinion position. The camera uses a two-screw [short lens holder](models/#short-m12-lens-holder) and two printed pieces that locate its PCB over the LiDAR.

| Assembly | Where to identify it | What to check when refitting it |
| --- | --- | --- |
| Rear drivetrain | Motor, pinion and split axle behind the battery carrier. [Assembly photograph](docs/figures/rear-drive-module-november.jpg) | The two helices mesh across their faces and turn without tight spots. |
| Steering linkage | KST servo, short adjustable link and transverse tie rod under the tower. [Assembly photograph](docs/figures/front-steering-assembly.jpg) | Straight ahead matches servo centre and both wheels clear the tower at full lock. |
| Power and compute | Battery carrier beneath the mainboard and Pi. [Bottom view](docs/figures/mainboard-bottom.jpg) | Both packs slide onto their contacts and latch. The logic and servo rails reach the intended voltage. |
| Tower and detachable nose | Upward lens above the LiDAR, paired floor sensors and depth modules in the nose. [Vehicle STEP](models/#complete-competition-vehicle) | The lens remains above the LiDAR axis, the nose locating pin seats and both floor sensors see the mat. |

For the long shell, our upright print project uses PLA with a 0.4 mm nozzle, 0.12 mm layers, a 0.20 mm first layer, two walls and five top and bottom layers. It uses 15% gyroid infill, automatic tree supports and an automatic brim. These settings belong to the approximately 231 mm shell. The shorter shell has its own model. [Complete vehicle STEP](models/#complete-competition-vehicle) · [Short shell](models/#short-shell-for-perpendicular-parking)

### Rear axle

1. Seat the steel balls in the twelve pockets of the centre gear. Fit one drive plate to each side of the ball ring and align the plates with the respective halves of the TS05042 axle. With the centre gear held still, turn one axle half by hand and check that the other can turn in the opposite direction. Turn the centre gear to check that both sides can be driven through the plates.
2. Fit the rear axle and motor to the [cradle and opposite bearing support](models/#rear-mounts-and-cooling) for the matching chassis version. Fit the [21-tooth pinion and 60-tooth differential gear](models/#drivetrain-gears) so the two helical sections engage across the gear faces. With the batteries removed, turn the drivetrain by hand through a full gear revolution and check for tight spots or contact with the chassis.
3. Fit the [rear rims](models/#wheel-rims) and tyres. Match the rim to its axle side. Check that the wheel mounts are secure and that the tyres clear the chassis and wiring. A loose wheel mount can let the car travel farther or change heading during braking. We isolated that fault before repeating the [later braking comparison](docs/testing/drivetrain.md#braking-tests).

![Steel balls seated around the centre gear](docs/figures/ball-differential.jpg)

*Differential with one drive plate removed.*

![Rear wheel, centre gear and motor pinion installed](docs/figures/assembled-drivetrain.jpg)

*Motor pinion and assembled differential.*

### Front axle

1. Fit the two knuckles, which carry the front wheels, at the chassis pivots. Attach the printed rod between their steering arms so the two wheels steer together. The pivots are 92 mm apart in the model. The CAD shows which arm goes on each side. [Chassis parts and top view](models/#main-chassis)
2. Fit the hubs, front rims and tyres. Connect the KST MR320 servo's output arm to one knuckle using the separate adjustable ball-joint link. Its attachment point is visible beside the servo in the photograph. [Front rim models](models/#wheel-rims)
3. Check the linkage by hand with the servo link detached. After the electrical checks, match the mechanical straight-ahead position to the [servo centre calibration](docs/operations/calibration-and-test-suites.md#steering-centre-calibration). Check travel in both directions with the wheels lifted and the tower fitted. The servo link, transverse link and tyres all need clearance at full steering.

![Front axle with the KST servo and the adjustable metal link to the steering arm exposed](docs/figures/front-steering-assembly.jpg)

*Front axle with the sensor tower removed. The threaded ball-joint link is visible beside the servo.*

### Electronics and sensors

1. Mount the floor-facing OTOS over its opening while the front of the chassis is accessible. With the car resting on its tyres, measure **20 mm from the optical window to the mat** and confirm the opening is clear. The [mounting-height tests](#choosing-the-floor-sensor-height) explain this dimension. The [recorded mount profile](docs/testing/field-2225a/record.json) identifies the offsets for the replacement sensor. The [original sensor settings](docs/operations/calibration-and-test-suites.md#floor-odometry-for-the-validation-build) belong to the corresponding installation. If the position or orientation changes, measure the new offsets and recalibrate.
2. Fit the [battery carrier](models/#battery-and-mainboard-carrier) and populated mainboard as shown in the underside photograph. Align the contact pins with the two bay guides at the centre divider. Mate the Pi to the board through the GPIO bridge. Leave the packs out while connecting the motor, steering servo, fans and switches. The [electrical reference](schemes/#board-connections-and-software-settings) gives contact order as viewed from the board. Check connector orientation and the fitted converter outputs before connecting the Pi, servo or sensors.
3. Fit the [scanner support and lower tower surround](models/#sensor-tower) at the front of the chassis. Seat the LiDAR so its rotating head clears the surround.
4. Align the [carrier plate and PCB frame](models/#camera-carrier-and-pcb-frame) at their four mounting holes. Seat the camera with the lens facing straight up. Looking down from above, its centre should coincide with the LiDAR's rotation axis. Route the ribbon through the shark fin to the Pi, clear of the steering and scanner. Fit the upper cover and check that it leaves the lens aperture clear. After reassembly, run the [stationary ring alignment check](docs/operations/calibration-and-test-suites.md#camera-and-lidar-alignment).

The four carrier joints sit on 21.0 × 13.5 mm centres. The frame has 2.0 mm through-holes and the plate has 1.28 mm pilot bores. The short lens holder uses a separate pair of 1.8 mm bores, 20.0 mm apart. On replacement printed parts, check the screw engagement and clearance to the PCB before tightening. [Carrier geometry](models/june-sensor-tower/camera-mount-meshes.json) · [Lens holder geometry](models/june-sensor-tower/short-m12-lens-holder.json)

![Battery contact pins, pack carriers and lower mainboard converter](docs/figures/mainboard-bottom.jpg)

*Battery bays and lower converter.*

![Dimensioned underside and rear elevation of the two-bay battery and mainboard carrier](docs/figures/competition-battery-carrier.svg)

*The 125.0 mm carrier spans the chassis. Access to the two packs is from below, while the mainboard is supported above them. [Carrier CAD and mounting details](models/#battery-and-mainboard-carrier)*

![Upward-facing fisheye camera mounted above the LiDAR](docs/figures/concentric-sensors.jpg)

*Camera and scanner on the same axis.*

### Nose and bodywork

Fit the nose to the chassis base by seating its locating pin in the matching opening. The pin returns the nose to the same position when that part is replaced. Fit the shell after the wiring and linkage checks. Confirm that the guides seat, the magnetic spring contacts meet without trapping wires, and the steering still clears the bodywork at both limits. [Vehicle CAD and projections](models/#complete-competition-vehicle)

| Chassis and detachable nose | Locating joint |
| --- | --- |
| ![Printed chassis base and detachable nose set out before assembly](docs/figures/nose-and-chassis-joint.jpg) | ![Detail of the printed nose locating pin and corresponding feature in the chassis base](docs/figures/nose-locating-pin.jpg) |

*The left view shows where the nose meets the chassis. The close-up shows the pin and the opening that locate the joint.*

The international nose houses the two depth modules and the mirrored OTOS pair. Keep both optical windows clear and check their height with the car on its tyres. The primary stays on the main I²C bus and the secondary connects to its own adapter. [Floor-sensor placement](#measuring-motion) · [Secondary OTOS wiring](config/pi5/#second-otos)

### First powered checks

Use the [board parts list](schemes/#board-design-files) and [wiring checks](schemes/#wiring-checks-on-the-assembled-board) to trace each connection from the board to its device. Leave the motor and servo disconnected during the [sensor preview](#checking-the-sensors-before-driving). The LiDAR map should update, the camera should show the ring, and the OTOS pose should respond when you move the car by hand. Check the physical start switch in the same preview before reconnecting either actuator.

After the sensor checks, stop the preview and power down before connecting the motor and servo. On a raised chassis, use the drive and steering checks for the installed profile. With the [original-motor application](#running-the-original-motor-application), confirm that a forward command turns the wheels forwards and the logged encoder speed has the same sign. The [west-bay competition configuration](#competition-configuration) uses onboard optical speed and disables encoder acquisition. Check both steering limits with the tower and shell fitted. Use the [steering and drive calibrations](docs/operations/calibration-and-test-suites.md) for subsequent checks on the mat. Repeat the [camera ring alignment](docs/operations/calibration-and-test-suites.md#camera-and-lidar-alignment) after disturbing the camera, lens holder or scanner.

## 12. Software installation and startup

The same program can place a wall differently if the LiDAR driver gives its scan a different timestamp. To reproduce a recorded drive, start with the source, launch settings and device setup used for that drive. The Raspberry Pi 5 runs Ubuntu 24.04 for ROS 2 Jazzy driver support. We used Python 3.12 because the team could develop and test in a language we already knew. In the packaged field build, the LiDAR has its own ROS 2 subscriber process so localisation can receive scans independently of planning and camera work. [Device setup](#devices-and-services-on-the-prepared-pi) · [Recorded startup options](#checking-a-recorded-launch-configuration)

### Source and build reference

Start with the [vehicle bill of materials](#vehicle-bill-of-materials) and the [assembly guide](#11-chassis-assembly). The release notes identify the journal, CAD, wiring and software as one edition. The table below shows which build and settings answer each reproduction question. [Release notes and file check](RELEASE.md)

| If you want to reproduce | Start here | Configuration that matters |
| --- | --- | --- |
| The west-bay timing drives | [Competition source, manifest and field results](src/competition/) | The launcher used the current motor's Drive/Brake model, a 0.90 m/s maximum request and a 40% forward duty ceiling. Encoder acquisition was off. The fixed-course trials measure drivetrain and controller timing. |
| The parked-clearance calculation from run 2225a | [Recorded controller and optical measurements](docs/testing/field-2225a/) | The calculation places the body outline at each camera's estimate of the stopped rear-axle position. |
| The 105-drive live-sign campaign | [Original-motor source](src/previous-version/) and [recorded launch arguments](docs/testing/REPRODUCING.md#matching-the-validation-settings) | The car detected live signs and parked perpendicular to the wall. The saved launch arguments identify each run's controller settings. |

### Checks without robot hardware

From the repository root on a desktop with Python 3.12, run the short evidence check with no extra packages. It recounts the Obstacle campaign finishes, reads the field command log, exercises the parking rest check and verifies the competition source. [Reproduction guide and expected output](REPRODUCE.md)

```bash
python3 tools/experiments/reproduce.py
```

For the full numerical export, run `python3 tools/experiments/journal_results.py`. To exercise the colour classifier separately, install NumPy and OpenCV and run `python3 -m src.tests.cammanager_classifier_synthetic`. It supplies synthetic frames and a substitute camera binding.

| To inspect | Tool and input |
| --- | --- |
| Why a corner enters the next lane early or late | Use the [corner waypoint editor](docs/testing/REPRODUCING.md#editing-a-corner-transition) with a copy of the archived JSON. It shows the entry and exit lanes while the positions and headings are edited. |
| Whether floor odometry loses distance or a sweep is distorted | Use the [LiDAR diagnostic viewer](docs/operations/calibration-and-test-suites.md#drivebase-speed-calibration) with a saved scan index and its NPZ chunks. Review the wall alignment and save it alongside the recording. |
| Which camera or estimator contributed a position difference | Open the [Optical Motion Tracking replay](docs/tracking/USAGE.md#replaying-the-included-example) on the included worked example. It pairs the trajectories with the actual frame times and detection status. |
| How a late obstacle decision changes the next three passes | Inspect the [closed-loop mission model and replay](models/simulink/full-mission/) and compare side and body clearance at each crossing. |

### Devices and services on the prepared Pi

| Interface | Prepared Pi configuration | What to check |
| --- | --- | --- |
| RPLIDAR S3 | `rplidar.service` starts a local Slamtec ROS 2 build. The S3 uses `/dev/ttyAMA0` at 1,000,000 baud, DenseBoost, angle compensation enabled and frame `laser`. The local driver sets the default scan frequency to 15 Hz. | Confirm `sensor_msgs/msg/LaserScan` on `/scan` and check its observed rate. If the driver changes, recheck the scan timing before reusing the earlier timestamp correction settings. |
| IMX219 | Camera on CAM0 with local libcamera build `fe601eb6` and libpisp 1.3.0. The program requests a 1100 × 1100 YUV420 stream and uses the installed IMX219 tuning profile. | Check which Python binding the interpreter resolves. The prepared machine has both a distro package and a local build under `/usr/local`. The [Raspberry Pi camera guide](https://www.raspberrypi.com/documentation/accessories/camera-software.html) documents the PiSP pipeline build. |
| OTOS and GPIO inputs | The primary floor sensor uses I²C bus 1 at 400 kHz. The secondary uses a [separate I²C adapter](config/pi5/#second-otos). The encoder uses RP1 GPIO20 and GPIO21. The physical start input uses GPIO4, active low with a pull-up. The original-motor build uses `/dev/gpiochip4` for these lines. | Check device access as the robot user. Confirm the GPIO controller behind the device path before applying the [connector mapping](schemes/README.md#board-connections-and-software-settings) to another installation. |
| Steering, lights and motor | The local `pwm-pi5` overlay binds GPIO12, 13, 18 and 19 to RP1 PWM0. `setup-pwm.service` exports the four channels on `pwmchip0` with group access for `pwm`. | Check that the robot user can write to `duty_cycle` for channels 0–3. The [PWM module](src/previous-version/src/prod/robot_core/hw_pwm.py#L6) gives the assigned output and frequency for each channel. |

The serial port and 15 Hz settings come from the LiDAR setup. In the version used in the earlier wall-spacing replay, the estimator adds 34 ms to the ROS scan message's timestamp and reverses the beam order. The packaged receiver converts the scan's start time to the Pi's monotonic clock, the clock also used for the odometry samples. It uses the interval between beams to recover each beam's measurement time and assigns the wall fit to the middle of that sweep. Match the timing convention to the software version you are reproducing. [LiDAR setup](config/pi5/#lidar-driver) · [Beam-order experiment](docs/testing/lidar-motion.md)

### Python environment

The prepared Pi uses a virtual environment with system packages visible. Its launcher sources ROS Jazzy and puts the local camera build ahead of the Ubuntu copy. Start from the repository root after building the [platform dependencies and installing the pinned wheels](config/pi5/#from-an-empty-sd-card).

```bash
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
export PYTHONPATH="/usr/local/lib/python3/dist-packages:/usr/local/lib/python3.12/dist-packages:/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="/usr/local/lib/aarch64-linux-gnu:/usr/local/lib:/usr/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

The camera paths above match the archived AArch64 build. Keep this environment active for the binding check and application commands.

The recorded Pi environment uses Python 3.12.3 on kernel `6.8.0-1052-raspi`, with gpiod 2.4.2, sparkfun-qwiic-otos 2.0.0, sparkfun-qwiic-i2c 2.0.0 and smbus2 0.6.1. Ubuntu supplies NumPy 1.26.4 and GPIO Zero 2.0.1. ROS Jazzy and the local camera build supply their own bindings.

### Checking the sensors before driving

For the initial bench check, leave the drive motor and steering servo disconnected and stop any existing application instance. If a LiDAR service already publishes `/scan`, keep it running. On a fresh Pi, start the UART driver in a separate terminal before launching the preview. In the application terminal, load ROS and the Python environment and work from the repository root. The application user needs access to the serial and I²C devices. [Start the LiDAR driver](config/pi5/#lidar-driver)

```bash
python3 --version
python3 -c "import numpy, cv2, qwiic_otos, rclpy, libcamera, gpiod; print(libcamera.__file__)"
ros2 topic info /scan --verbose
ros2 topic hz /scan
```

Start the competition application with the live-field profile and motor output disabled. This runs the same perception and localisation processes used by that profile on the field. Open `http://127.0.0.1:8080/debug` locally on the Pi.

```bash
python3 src/competition/commission.py preview
```

| Interface | What to see before reconnecting the actuators |
| --- | --- |
| LiDAR | `/scan` publishes steadily. The prepared 15 Hz driver delivered 23 distinct sweeps at 15.01 Hz in the stationary sensor check. |
| Colour camera | The live preview updates and shows the fisheye ring. The stationary check captured three distinct frames while the other sensors also supplied data. |
| Primary floor sensor | Position and heading respond when the car is moved by hand. With the car stationary, the ten recorded speed samples stayed below 0.5 mm/s. |
| Start switch | In the physical input mode, inactive reads `gpio=1` and active reads `gpio=0`. Return it to inactive after checking it. |

For the revised or a rebuilt nose, pass `--primary-profile PATH` with the [measured mount and scale values](docs/operations/calibration-and-test-suites.md#floor-sensor-profiles-for-the-competition-application). The packaged default is the v50 profile from the west-bay timing runs. Add `--secondary-bus N` for the second sensor, using its Linux adapter number from the [wiring check](config/pi5/#second-otos). Without a `--secondary-profile PATH` override, the application mirrors the selected primary position and heading and uses unit scale for the secondary. The console reports which stream qualified. Stop the preview and power the car down before reconnecting either actuator. [Stationary sensor record](docs/testing/data/stationary-sensors-2026-11-23.json)

#### Checking a recorded launch configuration

A saved list of startup options only records the values a run supplied explicitly. The rest come from the defaults in that particular source revision. For one of our recorded sign passes, the same arguments produce a 0.72 m/s corner limit in the campaign build and 0.89 m/s in the later build. The later service also added `--navigation-party-mode` at launch. Use the campaign parser with the saved arguments when reproducing the Obstacle campaign. [Recorded options](docs/testing/REPRODUCING.md#matching-the-validation-settings) · [Resolved settings compared](docs/testing/REPRODUCING.md#comparing-launch-defaults-across-builds)

The [recorded pillar passage](docs/testing/obstacle-decision.md) uses the campaign runner and the launch data distributed with this journal. From the root of this journal checkout, set `CAMPAIGN_CHECKOUT` to the directory containing the [campaign source at revision 8de7b26](https://github.com/carltron-aero/Carltron-FE-2026/tree/8de7b26e218774c835904f282e59f043ab907d02). The command loads the data here and starts the runner in that directory with drive control disabled. Keep the motor and servo disconnected as above.

```bash
CAMPAIGN_CHECKOUT="$HOME/carltron-campaign"
python3 - "$PWD/docs/testing/data/june-validation-configurations.json" "$CAMPAIGN_CHECKOUT" <<'PY'
import json
import os
import sys
from pathlib import Path

data_path = Path(sys.argv[1]).resolve(strict=True)
campaign_root = Path(sys.argv[2]).resolve(strict=True)
runner = campaign_root / 'src/tests/perception_web_test.py'
data = json.loads(data_path.read_bytes())
by_run = {entry['run_id']: entry['arguments'] for entry in data['runs']}
by_args = {entry['id']: entry['argv'] for entry in data['argument_lists']}
argv = by_args[by_run['2026-06-14_17-52-09']]
os.chdir(campaign_root)
os.execv(sys.executable, [sys.executable, str(runner), *argv,
                          '--no-drive-control', '--host', '127.0.0.1',
                          '--web-debug', '--camera-web-debug'])
PY
```

This startup checks the selected flags and sensor interfaces. The live driver timing, the placement and the obstacle arrangement determine what those sensors observe.

### Running the original-motor application

On the prepared Pi, `setup-pwm.service` prepares output permissions, `rplidar.service` publishes scans and `midcmbfol.service` starts the application. The recorded automatic startup passed `--navigation-party-mode`. The manual command below uses the original-motor application defaults, with that option off. To repeat an earlier test, check the `argv` in its run manifest and use the matching source revision.

For a manual test, stop `midcmbfol.service`, leave the LiDAR driver running and enter the repository root in the prepared environment. Start with the wheels lifted.

```bash
sudo systemctl stop midcmbfol.service
source /opt/ros/jazzy/setup.bash
python3 src/previous-version/src/tests/perception_web_test.py
```

DriveBase control is enabled by default, with the physical start/deadman input gating motion. Check the start input, motor neutral, steering limits and process shutdown before ground testing. The [calibration procedures](docs/operations/calibration-and-test-suites.md) cover OTOS heading and scale, steering centre and drivetrain response.

The [systemd examples](config/pi5/#optional-systemd-setup-on-a-separate-pi) give the startup sequence for a separate Pi with configurable paths.

### Competition configuration

The [combined application](src/competition/current/) uses one launcher for Open and Obstacle and can be supervised by the dedicated systemd unit. The live-field procedure below exercises the earlier commissioning adapter. Its saved launch settings remain useful for reproducing the associated experiments.

#### Commissioning on a live field

The [live-field launcher](src/competition/commission.py) uses the current-motor profile and a 0.90 m/s command ceiling. It keeps the physical start input, automatic mode and direction detection, onboard sign observations and the 60 ms command watchdog. Run `python3 src/competition/commission.py check` with the calibration arguments you intend to use. It needs NumPy and prints the resolved settings without opening devices. Check that preview reports `drive_enabled: false` and field reports `start_source: physical`, `start_gate: true`, automatic mode and direction, and `virtual_signs: false`. Pass the same calibration arguments to `preview` and `field`.

After the raised-wheel checks in [assembly](#first-powered-checks), use a local Pi terminal and [check that Wi-Fi and Bluetooth are blocked](docs/operations/runbook.md#competition-and-development-radio-modes). The official-run profile checks this at startup. Start `python3 src/competition/commission.py field` in that foreground terminal for a supervised field check. Keep the main power switch accessible. In an empty Open layout, confirm that the car detects the direction, completes three laps and stops in the finish section. In an Obstacle layout, start in the bay with physical red and green traffic signs. Check the passing side at every sign, the three lap crossings and the parked footprint inside the bay.

Keep the timestamped `logs/<run-id>/run_manifest.json` from the repository root with the field layout. It records the launch arguments, the active camera offset, the effective floor-sensor settings and the SHA-256 of a supplied primary profile. Record the observed start, passing sides and finish alongside the layout in the [FE Test Suite](https://carltron-aero.github.io/fe-test-suite/).

The [Surprise Rule procedure](src/competition/sign-detector/#prepare-the-pi-and-check-the-profile) adds the two calibrated depth feeds to this same launch sequence. Its local sign profile record identifies the detector binary and calibration used for the run.

The packaged field profile uses the conservative Open line. The adaptive option chooses between the inside and outside lines using the corridor measurements. [Open route logic](#open-challenge-corridor) · [Open profile settings](docs/operations/main-script-flags.md#open-challenge)

#### Repeating the unloaded west-bay trial

Use the current motor and the single-sensor [v50 mount profile](src/competition/tools/measurement/profiles/otos-spare-h20-r180-straight-cal-v50.json) for this comparison. Clear the lanes of physical signs. This test supplies four sign slots to the planner and uses onboard wall observations to track the car. Position the rear-axle midpoint in the bottom bay at about (1.725, 0.115) m in mat coordinates, with the nose toward increasing X. The start window is X = 1.665–1.785 m, Y = 0.070–0.165 m and heading within 12° of the bottom straight. [Field coordinates](docs/testing/REPRODUCING.md#coordinates-and-timing) · [Saved sign slots and start bounds](src/competition/tools/measurement/competition_integration_run.py)

After the [stationary sensor checks](#checking-the-sensors-before-driving), use the same Pi environment for the field profile check. From the repository root, run:

```bash
python3 src/competition/run_west_bay.py stationary
```

The stationary profile inhibits propulsion and leaves out the extra image and depth workloads. Check for `stationary_qualified: true` in its `completion.json`. Stop the preview and power down before reconnecting the actuators. Confirm the field is clear before running `python3 src/competition/run_west_bay.py run` from the foreground Pi terminal. In this experiment the supervisor can authorise movement as soon as the stationary pose qualifies. Keep the main power switch accessible. Ctrl+C stops the trial. Look for three laps and `parked: true`. The original unloaded condition requested 0.90 m/s, used an upper motor duty of 40% and parked in 46.24 s. [West-bay settings and results](#timing-on-the-moving-car)

The west-bay runner separates the planner and motion workloads using four CPU cores and a delegated `systemd` CPU controller. On a replacement Pi, check the session before running the archived profile. `stat -fc %T /sys/fs/cgroup` should return `cgroup2fs`, `taskset -pc $$` should allow CPUs 0–3, and `systemd-run --user --scope -p Delegate=cpu true` should succeed. For each attempt, look under `src/competition/integration-runs/west-bay-*/west-bay/` for `completion.json`. If a startup check fails, read `console.log` and `settings.json` for the same attempt before changing the profile. [CPU allocation in the archived launcher](src/competition/run_clean_pair.py)

The [original paired launcher](src/competition/run_clean_pair.py) also runs the loaded condition. That condition uses the image and depth workloads from the original experiment fixture set.

For the current mirrored floor-sensor installation, the competition motion process accepts a separate bus number and calibration for the secondary floor sensor. The [dual-OTOS settings](src/competition/#dual-floor-odometry) describe the startup option and the stationary check for both streams.

For an autonomous scoring run, verify that Wi-Fi and Bluetooth are blocked before placing the car. The [archived radio helpers](config/pi5/#restoring-the-radio-controls) reproduce the prepared Pi’s separation between radio control and application startup. The [runbook](docs/operations/runbook.md#competition-and-development-radio-modes) gives the local-console checks for both the current state and the next boot.

## Vehicle bill of materials

This inventory follows the international bodywork and replacement-motor build. The quantities are for one car. For board manufacture, the [mainboard BOM](schemes/maincarl/bom.csv) gives the individual component designators, footprints and supplier part numbers. The wiring drawings show which components receive battery voltage and which use a regulated supply. The assembly chapter shows how the parts fit together. [Power rails](schemes/#power-rails) · [Assembly](#11-chassis-assembly)

For a rebuild, use the [complete STEP assembly](models/#complete-competition-vehicle) to identify which side of the car each printed part fits. Use the parts list below for drivetrain, electrical and sensor purchasing, and the PCB parts list for a bare board. The lengths of the chassis fasteners depend on the joint and the available head clearance.

### Electronics, sensors and power

| Part | Qty | Model or specification |
| --- | ---: | --- |
| Computer | 1 | Raspberry Pi 5, 8 GB RAM |
| Storage | 1 | 128 GB microSDXC card |
| Processor cooler | 1 | Raspberry Pi 5 Active Cooler |
| LiDAR scanner | 1 | Slamtec RPLIDAR S3 |
| Floor odometry | 2 | SparkFun OTOS, SEN-24904. The units mount on opposite sides of the chassis centreline. |
| Camera board | 1 | Waveshare IMX219-200 |
| Fisheye lens | 1 | Arducam LN010, 0.76 mm focal length, M12 |
| Camera ribbon cable | 1 | Raspberry Pi camera FPC, 150 mm |
| Depth modules | 2 | DFRobot SEN0581 (Sipeed MaixSense-A010). Both are mounted in the nose. The right unit was checked over USB with the left disconnected. |
| IMU | 1 | Adafruit BNO085 |
| Drive motor | 1 | Pololu 25D HP brushed encoder gearmotor, part #4841 |
| Motor bridge | 1 | Texas Instruments DRV8871 module |
| Steering servo | 1 | KST MR320 V2.0, 180° |
| Mainboard | 1 | Team-designed four-layer PCB. [Board fabrication and parts files](schemes/#board-design-files) |
| GPIO bridge | 1 | Team-designed Raspberry Pi 5 interface PCB |
| Logic converter | 1 | Step-down converter, 5.1 V output setting, rated 5 A |
| Steering converter | 1 | Step-down converter, 8.4 V output setting, rated 3 A |
| Battery packs | 2 | LP-E6-format lithium-ion packs, approximately 22 Wh each as listed, wired in series |
| Chassis fans | 2 | 25 × 25 × 6 mm, listed as 8 V in the assembly inventory |
| Lighting driver | 1 | MX1508 |
| Front light | 1 | White COB LED strip |
| Rear light | 1 | Red COB LED strip |
| Shell connector | 2 | Four-pole magnetic spring contacts, one mating pair |
| Motor harness lead | 1 | Six-contact JST PH, 100 mm |
| Silicone leads | 4 | 24 AWG, 200 mm each |

### Chassis, steering and drivetrain

| Part | Qty | Model, material or fabrication reference |
| --- | ---: | --- |
| Main chassis | 1 | [Team-designed PLA chassis](models/#main-chassis) |
| Battery and mainboard carrier | 1 | [PLA carrier](models/#battery-and-mainboard-carrier) |
| Sensor tower | 1 assembly | [Scanner support, lower surround and upper camera cover](models/#sensor-tower) |
| Camera PCB mounting parts | 1 each | [Carrier plate and PCB frame](models/#camera-carrier-and-pcb-frame) |
| Lens holder | 1 | [Short M12 holder](models/#short-m12-lens-holder) |
| Fan carrier | 1 | [Printed rear carrier](models/#rear-mounts-and-cooling) |
| Rear drive supports | 1 pair | [Motor-side cradle and opposite bearing support](models/#rear-mounts-and-cooling) |
| International bodywork | 1 assembly | [Current shell and separate front nose with locating pin](models/#complete-competition-vehicle) |
| Motor pinion | 1 | 21 teeth, opposed helical teeth, PETG-CF. [Gear files](models/#drivetrain-gears) |
| Limited-slip ball differential centre gear | 1 | 60 teeth, double-helical PETG-CF gear with twelve steel-ball seats |
| Differential clutch plates | 2 | One plate for each axle half, with adjustable clamp preload across the pair |
| Differential balls | 12 | Steel balls matched to the clutch plates and the Ø3.46 mm bores in the printed centre gear. [Gear model](models/#drivetrain-gears) |
| Rear differential axle | 1 | TS05042 split-axle assembly |
| Bearings | 4 | MR105ZZ |
| Bearings | 2 | SCY 16101 |
| Steering knuckles | 2 | [Printed side A and side B parts](models/#front-steering-parts) |
| Transverse steering link | 1 | Printed tie rod joining the two knuckles |
| Adjustable servo link | 1 | Metal ball-joint link from the servo horn to the knuckle |
| Front wheel hubs | 2 | RC steering hubs |
| Wheel rims | 4 | [Printed front and rear parts](models/#wheel-rims), one per side of each axle |
| Tyres | 4 | LEGO 30699, 43.2 × 14 mm |
| Shell magnets | 8 | Round, 10 mm diameter × 2 mm thick |
| Countersunk screws | By joint | M1.4–M2.5 and M3 are recorded. Fit length and head clearance against the mating parts. |

### Earlier and experimental configurations

The perpendicular-parking build used the original 12 V 25GA-371 encoder gearmotor, listed at 1,000 rpm, and the [short shell for perpendicular parking](models/#short-shell-for-perpendicular-parking). Use the [drivetrain comparison](docs/testing/drivetrain.md) to match each speed curve and encoder calibration to its motor.

The west-bay timing drives used the current motor and the single floor-sensor mount. The current nose houses two [depth modules](#measuring-the-height-of-a-sign) and a mirrored pair of floor sensors. The detachable height fixtures and Optical Motion Tracking marker carrier attach to the car's [mounting points for experiments](#replaceable-nose-and-test-fixture-mounts).

## Appendix A. Annotated control source

The listings add explanatory comments to the validation controller at revision `8de7b26`. Each follows a measurement through to an action. For the current build, see the shorter excerpts on [command expiry](#from-the-mission-command-to-the-pwm-outputs) and [gate selection](#building-a-route), and the measured [parallel-parking handoff](docs/testing/field-2225a/).

### LiDAR motion compensation

As the scanner turns, the car moves. Projecting every beam from the same pose can make a straight wall look displaced or skewed. Each beam's index gives its order in the sweep. Multiplying that index by the interval between measurements gives the time since the sweep started. The worker looks up the odometry pose at that time and projects each return into field coordinates before fitting the walls. The vectorised calculation applies that correction to a whole sweep. [Measured wall-pair comparison](docs/testing/lidar-motion.md)

[Assign each retained beam an acquisition time](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L11481-L11496)

```python
def _lidar_beam_point_times(
    start_t: float,
    reference_t: float,
    keep_indices: np.ndarray,
    range_count: int,
    time_increment: float,
    beam_time_order: str,
) -> np.ndarray:
    # Use indices in the original scan so discarded beams leave the timing intact.
    keep = np.asarray(keep_indices, dtype=float)
    if float(time_increment or 0.0) <= 0.0:
        # Beam timing is unavailable, so use the common sweep time.
        return np.full(keep.shape, float(reference_t), dtype=float)
    order = str(beam_time_order or "forward").strip().lower()
    if order == "reverse":
        # The last array element is the first beam acquired in this ordering.
        max_index = max(int(range_count) - 1, 0)
        return float(start_t) + (max_index - keep) * float(time_increment)
    return float(start_t) + keep * float(time_increment)
```

[Project using the beam poses and the field anchor](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L14993-L15009)

```python
    if not args.no_lidar_deskew and time_increment > 0.0 and ranges_kept.size:
        if bool(getattr(args, "lidar_vectorized_deskew", True)):
            # Interpolate one odometry pose per beam acquisition time.
            local_x, local_y, local_h = _poses_at_arrays_from_history(point_times, history, current_pose)
            # Rotate and translate those local poses by the fixed field anchor.
            anchor_h = math.radians(anchor.h)
            ca, sa = math.cos(anchor_h), math.sin(anchor_h)
            display_x = anchor.x + ca * local_x - sa * local_y
            display_y = anchor.y + sa * local_x + ca * local_y
            display_h = ((local_h + anchor.h + 180.0) % 360.0) - 180.0
            points_field_np = lidar_points_to_field_with_pose_arrays(
                points_lidar_np[:, 0],
                points_lidar_np[:, 1],
                display_x,
                display_y,
                display_h,
                args,
            )
            deskew_mode = "vectorized_worker"
```

If the data has no usable time interval between beams, the code uses one reference time for the whole sweep. The field anchor is the shift and rotation that line up the car's local motion estimate with the fixed map.

### Confirming a pillar colour

A second vote for red is useful only if it comes from a second observation. The camera and navigation loops run independently, so two requests can return the same frame, or a fresh request can retrieve a frame from before the car stopped. The two blocks below show what the validation-campaign controller admits during a colour-confirmation hold and how it prevents the same observation from supporting a pass twice.

[Screen each colour observation](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/navigation_global.py#L1013-L1034)

```python
def _color_confirmation_measurement_sample(measurement: dict, now: float, args) -> tuple[dict | None, str]:
    # Count a real observation at most once, even if the planner sees it again.
    measurement_id = str(measurement.get("measurement_id", "") or "")
    if not measurement_id:
        return None, "missing_id"
    if measurement_id in _HYBRID_STATE.color_confirmation_seen_measurement_ids:
        return None, "duplicate"
    if not bool(measurement.get("real_measurement", False)):
        return None, "not_real"
    request_t = _measurement_float(measurement, "request_t", 0.0)
    result_t = _measurement_float(measurement, "result_t", 0.0)
    start_t = float(_HYBRID_STATE.color_confirmation_start_t or 0.0)
    settle_t = float(_HYBRID_STATE.color_confirmation_settle_until_t or start_t)
    # Use observations from this hold, after the gain settling interval.
    if request_t > 0.0 and request_t < start_t:
        return None, "before_hold"
    if result_t > 0.0 and result_t < start_t:
        return None, "before_hold"
    if request_t > 0.0 and request_t < settle_t:
        return None, "gain_settle"
    # Reject old frames even when their requests belong to the current hold.
    max_age_ms = max(0.0, float(getattr(args, "navigation_color_confirmation_max_measurement_age_ms", 150.0)))
    age_ms = _measurement_float(measurement, "age_ms", float("nan"))
    if max_age_ms > 0.0 and (not math.isfinite(age_ms) or abs(age_ms) > max_age_ms):
        return None, "stale_frame"
```

[Record which accepted measurement has contributed](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/navigation_global.py#L4297-L4304)

```python
                # Retain the same ID in the vote history and the diagnostic trace.
                _HYBRID_STATE.color_confirmation_seen_measurement_ids.add(sample["measurement_id"])
                _HYBRID_STATE.color_confirmation_last_sample_key = sample["measurement_id"]
                _HYBRID_STATE.color_confirmation_samples.append(sample)
                _HYBRID_STATE.color_confirmation_all_samples.append(dict(sample))
                measurement_debug["last_measurement_id"] = sample["measurement_id"]
                measurement_debug["last_sample_label"] = sample["label"]
                sample_added_count += 1
            sample_added = sample_added_count > 0
```

The first block accepts only new camera observations. It checks when the car starts waiting for colour and whether the camera has had time to settle after a gain adjustment. The second block remembers which measurement IDs have already contributed so one observation cannot count twice. The driving chapter follows these steps for a recorded red sign.

### Choosing the Open route

One side probe can report a smaller gap simply because the car is off-centre. Adding the left and right clearances gives the corridor width when the car is aligned with the walls. Each valid measurement votes wide or narrow. Until enough votes agree, the adaptive planner keeps the outside line. A confirmed wide straight can use the inside line. [Open route strategy](#open-challenge-corridor) · [Measured route changes](docs/testing/open-layout-matching.md#recorded-route-changes)

[Validate the lateral measurements and form a width estimate](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L11005-L11012)

```python
    # A width estimate needs enough returns on both walls.
    if left_count < min_points or right_count < min_points:
        return {"valid": False, "reason": "side_points_low", "left_count": left_count, "right_count": right_count}
    # Both terms are positive distances. Summing them cancels lateral offset.
    left_m = float(np.median(by[left]))
    right_m = float(np.median(-by[right]))
    gap_m = left_m + right_m
    if not math.isfinite(gap_m) or gap_m < 0.35 or gap_m > 1.35:
        return {"valid": False, "reason": "gap_invalid", "left_count": left_count, "right_count": right_count, "gap_m": gap_m}
    threshold = float(getattr(args, "free_race_inner_gap_threshold_m", 0.80) or 0.80)
```

[Require enough agreement to classify the straight](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L574-L597)

```python
def _free_race_inner_refresh_section(section_state: dict, args) -> None:
    far_count = int(section_state.get("far_count", 0) or 0)
    close_count = int(section_state.get("close_count", 0) or 0)
    samples = far_count + close_count
    section_state["samples"] = samples
    gaps = [float(value) for value in section_state.get("gaps_m", []) if value is not None]
    section_state["median_gap_m"] = float(np.median(np.asarray(gaps, dtype=float))) if gaps else None
    min_samples = max(1, int(getattr(args, "free_race_inner_gap_min_samples", 3)))
    consensus = max(0.50, min(1.0, float(getattr(args, "free_race_inner_gap_consensus", 0.70))))
    # Require the minimum number of samples before classifying the corridor.
    if samples < min_samples:
        section_state["classification"] = "unknown"
        section_state["confidence"] = 0.0
        return
    far_ratio = far_count / samples if samples else 0.0
    close_ratio = close_count / samples if samples else 0.0
    if far_ratio >= consensus:
        section_state["classification"] = "far"
        section_state["confidence"] = float(far_ratio)
    elif close_ratio >= consensus:
        section_state["classification"] = "close"
        section_state["confidence"] = float(close_ratio)
    else:
        section_state["classification"] = "unknown"
        section_state["confidence"] = max(float(far_ratio), float(close_ratio))
```

[Keep the outer lane until wide is confirmed](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/navigation_global.py#L373-L377)

```python
def _free_race_desired_entry(section: str, sections: dict, args) -> dict:
    classification = _free_race_section_classification(sections, section)
    # Move inside once the measured corridor is classified as wide.
    if classification == "far":
        return _free_race_lane_entry("inner_tight", args, "free_race_far_inner_tight", classification)
    return _free_race_outer_entry(args, f"free_race_{classification}_outer", classification)
```

The default threshold for a wide straight is 0.80 m. Once the planner has fixed the route, it aims for the next straight’s lane in the preceding corner so the car is lined up when it leaves the turn.

### Pure Pursuit steering

At a gate the route supplies a point the axle should pass through, but the servo needs an angle on every intervening tick. The first listing finds a target ahead along the sampled path. The next two express that target relative to the axle, find a circle tangent to the current heading and convert its curvature into a steering request. The distance along the path selects the target. The straight-line distance to it determines the circle.

[Pick a target along the sampled route](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/navigation_global.py#L4990-L4997)

```python
def _lookahead_point(path: list[dict], args, distance_m: float | None = None) -> dict:
    if not path:
        return {}
    # Distance here is measured along the path from the current route position.
    target = float(args.navigation_lookahead_m) if distance_m is None else float(distance_m)
    for point in path:
        if float(point["distance_m"]) >= target:
            return dict(point)
    # Use the final route sample when the path ends before the lookahead distance.
    return dict(path[-1])
```

[Calculate curvature in the vehicle frame](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/navigation_global.py#L5188-L5198)

```python
def _curvature_to_point(pose, target: dict) -> float:
    if not target:
        return 0.0
    dx = float(target["x"]) - float(pose.x)
    dy = float(target["y"]) - float(pose.y)
    h = math.radians(float(pose.h))
    # Rotate the target into the vehicle frame. Positive local Y means left.
    local_y = -math.sin(h) * dx + math.cos(h) * dy
    dist2 = dx * dx + dy * dy
    if dist2 <= 1e-6:
        return 0.0
    # The squared chord length sets the curvature for this lateral offset.
    return 2.0 * local_y / dist2
```

[Convert curvature to the signed steering request](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L5416-L5421)

```python
            wheelbase = float(getattr(args, "navigation_wheelbase_m", DEFAULT_ROBOT_WHEELBASE_M))
            max_steer = float(getattr(args, "navigation_max_steer_deg", DEFAULT_ROBOT_MAX_STEER_DEG))
            steering_sign = -1.0 if float(getattr(args, "drive_command_steering_sign", -1.0)) < 0.0 else 1.0
            curvature = float(navigation.get("curvature", 0.0) or 0.0) if reason == "ok" else 0.0
            # Convert path curvature into an axle steering angle and apply the travel limit.
            raw_steer = steering_sign * math.degrees(math.atan(curvature * max(wheelbase, 1e-6)))
            raw_steer = clamp(raw_steer, -max_steer, max_steer)
```

For a 0.30 m target chord and a 0.06 m lateral offset, the curvature calculation gives 1.33 per metre. With the wheelbase of 104 mm the corresponding steering magnitude is about 7.9° before the configured steering limit and actuator calibration.

### Speed feedback and drive PWM

These listings show how the validation-campaign controller uses speed feedback to calculate the duty it sends to the motor driver. Its starting estimate comes from the shaft encoder. At requests of 0.20 m/s or above it can use the speed measured by OTOS if the reading is recent. The controller uses the chosen measurement to correct the initial duty supplied by the drivetrain calibration.

[Choose feedback and retain the sample age](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/drivebase.py#L1294-L1319)

```python
    def _select_velocity_feedback(self, *, v_cmd: float, creep: bool, now: float) -> Tuple[float, str, Optional[float]]:
        # Start with shaft speed. Substitute floor speed when its sample qualifies.
        feedback = float(self.v_mps)
        source = "encoder"
        age_ms: Optional[float] = None
        if (
            bool(getattr(self.cfg, "external_velocity_feedback_enable", True))
            and (not creep)
            and abs(float(v_cmd)) >= max(0.0, float(getattr(self.cfg, "external_velocity_feedback_min_speed_mps", 0.20)))
        ):
            with self._timed_feedback_lock("select_velocity_feedback_read"):
                ext = self._external_velocity_filtered_mps
                ext_t = float(self._external_velocity_t)
                ext_source = self._external_velocity_source
            max_age_s = max(0.0, float(getattr(self.cfg, "external_velocity_feedback_max_age_s", 0.08)))
            if ext is not None and ext_t > 0.0:
                # The age check keeps delayed floor readings out of the speed loop.
                age_s = max(0.0, now - ext_t)
                if age_s <= max_age_s:
                    feedback = float(ext)
                    source = ext_source or "external"
                    age_ms = age_s * 1000.0

        with self._timed_feedback_lock("select_velocity_feedback_write"):
            self._feedback_mps = feedback
            self._feedback_source = source
            self._feedback_age_ms = age_ms
        return feedback, source, age_ms
```

[Apply signed throttle to the drive bridge](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/hw_pwm.py#L405-L420)

```python
def set_drive(throttle):
    #print("Drive Power: " + str(throttle))
    # The sign selects the PWM channel. Clear the other channel before driving.
    t = max(-1.0, min(1.0, float(throttle)))
    command_t = time.monotonic()
    if t > 0:
        set_fraction(PWM2_PATH, DRIVE_PERIOD_NS, 0.0)  # reverse off
        set_fraction(PWM3_PATH, DRIVE_PERIOD_NS, t)    # forward on
        _record_drive_state("drive", 0.0, t, throttle=t, command_t=command_t)
    elif t < 0:
        set_fraction(PWM3_PATH, DRIVE_PERIOD_NS, 0.0)  # forward off
        set_fraction(PWM2_PATH, DRIVE_PERIOD_NS, -t)   # reverse on
        _record_drive_state("drive", -t, 0.0, throttle=t, command_t=command_t)
    else:
        set_fraction(PWM2_PATH, DRIVE_PERIOD_NS, 0.0)
        set_fraction(PWM3_PATH, DRIVE_PERIOD_NS, 0.0)
        _record_drive_state("drive_zero", 0.0, 0.0, throttle=0.0, command_t=command_t)
```

The freshness window is 80 ms in those defaults. The PWM path clears the inactive drive channel before setting the active one. Braking uses a separate function.

In the packaged competition build, DriveBase checks optical or bridged onboard speed even at low requests, uses the rolling target model in forward motion and can switch out of Drive/Brake for a deliberate coast. The [measured calibration](docs/testing/drivetrain.md#competition-speed-feedforward) gives the fit and field results. [Competition velocity and PWM policy](src/competition/src/prod/robot_core/drivebase.py#L1427-L1519)

### Protective stops and recovery

An obstruction close to the bumper and a temporary loss of wall-based position can both require a stop, but the evidence for moving again differs. The first listing shows how a near-field LiDAR brake overrides planned speed. The next two show the validation-build localisation hold. Agreement across several scans can release it, and the validation-build timer can also release it without that agreement. Logging the reason let us reconstruct what happened in the two validation timeouts.

The competition motion process separately checks the age of the last accepted wall fit and the deadline of the drive command. Chapter 3 shows the actuator writer's deadline check and the conditions for returning to motion after a protective stop. [Current motion checks](#time-limits-and-recovery)

[Override the requested speed during near-field braking](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L5795-L5803)

```python
            if active_brake_active:
                # Clear both route speed and direct duty before requesting full brake.
                can_drive = False
                command["reason"] = "collision_lidar_hard_brake"
                command["target_speed_mps"] = 0.0
                command["raw_target_speed_mps"] = 0.0
                command["direct_drive_power"] = None
                command["brake"] = True
                command["brake_level"] = 1.0
                command["brake_preserve_steering"] = False
```

[Release the hold when the scan window has settled](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L1965-L1969)

```python
            min_ready = now >= float(self.localization_hold.get("min_until_t", 0.0) or 0.0)
            # Release on the settled path once the dwell and scan agreement both pass.
            if min_ready and len(self.localization_hold_settle_window) >= settle_size and settled_count >= settle_required:
                self._release_localization_hold_locked("settled", now, args)
            else:
                self._refresh_localization_hold_locked(args, now)
```

[Record the separate timeout release](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L1297-L1304)

```python
        min_remaining = max(0.0, float(hold.get("min_until_t", 0.0) or 0.0) - now)
        timeout_remaining = max(0.0, float(hold.get("timeout_until_t", 0.0) or 0.0) - now)
        hold["min_remaining_s"] = min_remaining
        hold["timeout_remaining_s"] = timeout_remaining
        hold["remaining_s"] = timeout_remaining
        # Log timeout separately from a release supported by settled scans.
        if timeout_remaining <= 0.0:
            self._release_localization_hold_locked("timeout", now, args)
        return dict(self.localization_hold)
```

The clockwise Open run recorded a settled release. The two Obstacle timeouts released with zero settled scans. The counterclockwise Open run continued from LiDAR braking into the separate reverse and creep states.
