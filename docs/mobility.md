# 1. Chassis, drivetrain and steering

[Engineering journal · Contents](../README.md#journal-contents)

## Laying out the sensors and chassis

Before we chose where to put the wheels and batteries, we looked at what the car would need to see. The walls, standard traffic signs and parking barriers stand upright on the mat. If we measure their faces at a height they all reach, we get the same top-down positions we would get by measuring at their bases. That let us use one 360° LiDAR scanner to measure ranges in a plane parallel to the mat. We mounted it low enough to intersect all three features. The side and rear views matter when the car is turning or leaving the bay, because the walls it uses to locate itself can be beside the car.

The LiDAR tells us where to look for a sign. Its colour tells us which side to pass. A forward-facing camera would lose sight of the sign as it moved alongside us. Mounting a wider-angle camera next to the scanner would keep more signs in view, but the two sensors would see a nearby sign at different bearings. The closer the sign, the more that offset would matter. We put an upward-facing fisheye camera directly over the LiDAR’s rotation axis so both sensors look from the same point in plan view. The lens is wide enough to see outward around the car even though it faces up. Those horizontal directions appear around a ring in the image. After aligning the sensors’ zero angles, we can take a bearing from the LiDAR and examine just that patch of the ring for colour.

![Orthographic vehicle side elevation showing the scanner and camera on a common axis, the rear shark fin and a full-height traffic sign on the same mat datum](figures/coaxial-sensing-concept.svg)

*Side elevation projected from the STEP assembly. The tyres and the 50 × 100 mm sign share the mat line and scale. The inset shows the straight ribbon run through the centre gap in the shark fin, with a face view to show the flat cable profile. [Vehicle CAD](../models/#complete-competition-vehicle) · [Sign dimensions](https://wro-association.org/wp-content/uploads/WRO-2026-Future-Engineers-Self-Driving-Cars-General-Rules.pdf#page=28)*

Stacking the sensors put the camera above the scan plane and the Raspberry Pi below it, so the camera ribbon has to cross that plane somewhere. We integrated a narrow rear extension into the LiDAR surround and call that extension the shark fin. The ribbon passes through the fin on its way down from the camera to the Pi. Keeping the crossing narrow and placing it directly behind the scanner confines the blocked LiDAR sightlines to the rear. The software accounts for that blind sector when deciding whether a previously mapped sign is still present. [Sensor selection and alignment](hardware.md#seeing-the-field)

| Shark fin on the assembled car | Fisheye lens with the cover removed |
| --- | --- |
| ![Side photograph with the shark fin labelled between the camera housing and the electronics deck](../v-photos/detail-right.jpg) | ![The uncovered fisheye lens and exposed ribbon mounted above the LiDAR](figures/concentric-sensors.jpg) |

*The side view shows the shark fin in profile. In the close-up, the orange ribbon exits the camera board behind the lens. The fin guides it down to the electronics.*

A scan of a straight wall tells us how far the car is from the wall and how it is angled. It gives little information about forward travel along that wall, because the distance and angle can stay the same while the car moves. We need a way to measure that forward travel, so we added a downward-facing optical tracking odometry sensor, or OTOS. It tracks the texture of the mat between LiDAR sweeps. To do that it needs a clear opening in the chassis and a repeatable height above the floor. [Floor-sensor mounting and tests](hardware.md#measuring-motion)

Those sensor positions shaped the base. The scanner sits low over the front axle, where both front wheels and the steering rods still need room at full lock. The OTOS window looks through the chassis beside that axle. A stock chassis would give us fixed wheel and battery positions and leave us to fit both mounts around them. We designed the base, tower, wheel mounts and battery carrier together in Onshape, a browser-based CAD tool that lets us share and version the same assembly. The CAD assembly lets us move the steering through its full travel and check each mount for interference before printing. We print the mounts separately so we can change a sensor position without replacing the chassis. [Chassis CAD and steering detail](../models/#main-chassis)

## Rear-wheel drive

The car has to accelerate along the straights, steer around signs and turn into or out of the bay at low speed. A smaller turning circle gives us more room to line up with the bay. We used a turning diameter below 45 cm as an early design target while choosing the wheelbase and linkage. For the parking controller we need two separate quantities. The rear-axle radius describes the path we command. The swept body tells us whether the bumper and wheels have room to follow it.

We considered four-wheel drive for traction and rear steering for a tighter turn. Driving the front wheels would put drive hardware into the steered axle beneath the sensor tower. Steering the rear wheels would add a second linkage near the drivetrain and battery carrier. Our CAD comparisons and early prototypes led us to use one motor at the rear and one steering servo at the front. That left the front axle clear for the steering travel and the two sensor mounts.

### Limited-slip ball differential

The outside rear wheel travels farther than the inside wheel in a corner. With a rigid axle, one or both tyres would scrub across the mat. We had previously used a conventional geared differential to let the wheels turn at different speeds. Its internal gears took up space and added backlash at each mesh. That play matters when the car changes from forward to reverse during parking, because some driveline movement is absorbed before torque reaches the wheels. We designed a compact **limited-slip ball differential** by building the differential into the final-drive gear itself.

The motor pinion drives the centre gear, which carries twelve steel balls. Two clutch plates press against the balls, one on each side, and each plate drives its own axle half. The two friction interfaces form a double-sided clutch. On a straight, they transmit torque to both wheels. In a turn, the balls roll between the plates, allowing the outer wheel to speed up and the inner wheel to slow by a corresponding amount. While both contacts roll, the centre gear turns at the average speed of the two axle halves, just as it does in a conventional differential. [Ball-seat geometry and rear assembly](../models/#drivetrain-gears)

The clutch preload is the force that presses the plates against the balls. Higher preload couples the two axle halves more strongly when one rear tyre loses grip. Lower preload lets the wheels turn at different speeds more freely in a tight corner. We increased the coupling after observing wheelspin on a clockwise bay departure. Steering angle and launch effort also changed in that session, so the departure results reflect those changes together.

The preloaded contacts remove the internal gear clearances of the earlier differential. When we rock the assembled car forward and backward, we measure about **3 mm of rolling free play** before the drivetrain takes up torque. That bench check includes the motor gearbox and the external pinion-to-differential mesh.

| Ball differential with one plate removed | Rear drivetrain with the current motor |
| --- | --- |
| ![Steel balls seated in the purple centre gear with one drive plate removed](figures/ball-differential.jpg) | ![Rear motor and limited-slip ball differential installed in the chassis](figures/rear-drivetrain-november.jpg) |

*Removing one clutch plate exposes the ball seats. The installed view shows the Pololu motor driving the differential through the pinion.*

The first straight teeth engaged unevenly and we observed vibration. Angling the teeth lets the next contact begin before the previous one releases. A single helix also pushes along its shaft, so we mirrored the tooth angles across the gear width to oppose that thrust. For the pinion and centre gear we chose carbon-fibre-reinforced PETG (PETG-CF) over the PLA used for many other printed parts. The tooth flanks have to retain their shape through repeated loaded contact. The print models show the double-helical teeth and the 19.45 mm spacing between the shafts. [Gear exports and CAD sections](../models/#drivetrain-gears)

In drivetrain endurance checks we recorded less than a 2% increase in drivetrain play after a reported test distance of more than 12 km. We retained the 21:60 gear pair through the motor change. Our inspection found no visible tooth-flank damage and no measurable change attributable to wear in the bench check.

Across the car's development, we recovered **about 18.1 km of driving from 2,096 individual drives**. That count includes 1,115 separately commanded calibration legs. A complete challenge attempt counts once, including parking. The archive total records use of the car across development builds. [Drive counts, distance estimates and coverage](testing/drivetrain.md#recorded-driving-distance)

| Tooth flanks | Complete rear drive on the bench |
| --- | --- |
| ![Close-up of the PETG-CF pinion and differential gear showing their double-helical tooth flanks](figures/gear-teeth-november.jpg) | ![Rear drive module with both wheels, the Pololu motor, pinion and differential assembled](figures/rear-drive-module-november.jpg) |

*Gear-pair inspection after the motor change. The close-up shows both halves of the double helix. The wider view shows the mesh between the motor and the right-hand wheel in the photograph.*

## Choosing the gear ratio

The gearing has to work at both ends of a run. We targeted **2.0 m/s** where the car has room to accelerate and a controllable 0.15 m/s for parking, where it has to reverse and settle at a precise position. A larger reduction gives the rear axle more torque for a given motor torque, but the motor then has to turn faster to reach the same road speed. We kept the 21-tooth pinion and 60-tooth differential gear when we fitted the Pololu 25D HP gearmotor. That gave us a **2.86:1 reduction** to assess against both targets.

| Configuration | Motor | Pinion → differential | Measured high-speed reference |
| --- | --- | ---: | --- |
| Regional build | 25GA-371 | 15 → 66 | ≈0.62 m/s, regional test |
| Original motor with final gears | 25GA-371 | 21 → 60 | 0.94 m/s, straight full-charge duty sweep |
| International Final build | Pololu 25D HP | 21 → 60 | 2.19 m/s, two sustained laps on a 1.10 m-radius circle |

At the same pinion speed, the 21:60 pair turns the wheels 54% faster than the regional 15:66 pair, with 35% less ideal torque multiplication. Using the nominal 43.2 mm tyre diameter, 2.0 m/s calls for about 2,530 rpm at the motor gearbox output with the 21:60 pair, compared with about 3,890 rpm with the old ratio. The duty sweep with the original motor established the baseline for this gear pair. The current motor reached our high-speed target with the same pair, and the low-speed tests below established usable parking effort without changing the gears again. [Previous motor calibration](testing/REPRODUCING.md#original-motor-duty-sweep) · [Current motor measurements](testing/drivetrain.md#sustained-speed-on-a-curve)

### Speed control with the current motor

The earlier controller found a starting duty for a desired speed from a measured lookup table. Duty is the fraction of each switching cycle spent driving the motor. That table called for about 59.4% at a 0.10 m/s request with the 25GA-371. When we carried that table over to the Pololu, a 0.38 m/s request produced a 73.4% starting command. Even after feedback subtracted its full eight percentage points, OTOS measured a peak of 0.94 m/s. Reusing the table would have given the planner a very different braking distance. [Commissioning trace](testing/drivetrain.md#competition-speed-feedforward)

We fitted the current motor's forward response using applied duty and OTOS speed from 124 rolling segments in 27 campaigns. On six held-out campaigns, the 95th-percentile prediction error 240 ms ahead fell from 0.201 m/s with a constant-speed forecast to 0.076 m/s with the selected linear model. The model predicts how the car's speed changes for a given motor duty. The controller solves that relationship in reverse, using the requested speed and acceleration to work out the duty to apply before checking the measured speed. This initial command is the feedforward duty. For example, it starts from 37.7% at a steady 0.70 m/s and 45.7% if the request is increasing at 1.0 m/s², before applying speed feedback and the duty ceiling. [Fit and archived controller](testing/drivetrain.md#competition-speed-feedforward)

In Drive/Brake mode the motor bridge drives during the commanded fraction of the cycle and brakes for the remainder. This gives the controller a way to slow the car on each cycle. It can also select coasting for small overspeed corrections. An expired command calls for braking. The forward fit is for rolling motion. Parking has separate calibration for breaking away from rest, keeping the car rolling in reverse and stopping the final turn. [Bridge output states](../src/competition/src/prod/robot_core/hw_pwm.py#L422-L454) · [Speed control](../src/competition/src/prod/robot_core/drivebase.py#L1455-L1492)

![Current motor calibration showing reverse rolling speeds at fixed effort and forward feedforward at two requested accelerations](figures/international-drive-calibration.svg)

*Left, reverse position slopes measured optically on the reverse bench trials. The 9% points reached the leg's distance limit before the four-second hold was over. Right, the forward equation's output before feedback and limits. The 40% line marks the cap in the west-bay timing field comparison.*

### Low-speed control and parking

The previous motor could drive at about 0.10 m/s. We set the current car's parking target at 0.15 m/s and tested what effort actually kept it moving. After a short powered launch, 7% reverse Drive/Brake effort let it stall and 8% gave mixed results. At 9%, Optical Motion Tracking measured **0.147 and 0.156 m/s** in two reverse legs. In a separate straight-line hold test, 46.2% Drive/Coast briefly gave 0.15 m/s and then stopped. At 46.6%, the car was still moving at 0.150 m/s late in the four-second hold. The difference is why we calibrate from sustained movement and keep the two switching modes separate. [Low-duty trials](testing/drivetrain.md#low-speed-validation-with-the-current-motor)

We also measured how long parking takes to get moving. For each leg the controller first supplies enough effort to start, then changes to the rolling setting once it observes displacement and sustained speed. In three reverse-entry trials per setting on the current motor, calibrated launch shortened the time to confirmed movement from **1.03–1.25 s to 0.09–0.11 s**. In a clockwise rehearsal repeat with freshly charged packs, reverse entry moved 5 mm in 0.17 s and the car parked 5.66 s after the lane stop. Its moving reverse-entry median was 0.121 m/s at a 0.15 m/s request. The same profile's earlier run needed retries and took 14.70 s from the lane stop. The repeat also followed a Pi reboot and we had no loaded voltage measurement. [Launch tests](testing/parallel-parking.md#launching-the-parking-legs) · [Charged-pack comparison](testing/drivetrain.md#low-speed-validation-with-the-current-motor)

Across 119 driven bay-test cycles with the current motor, **112 finished within the defined bay footprint** under the recorded containment check. Seven began but ended before a scored finish. These development runs covered several controller revisions, including bays with boundaries represented in software. [Parking outcomes and scoring](testing/parallel-parking.md#recorded-bay-test-outcomes)

### Sustained speed with the current motor

We used a 1.10 m-radius circle to check the 2.0 m/s target under sustained load. The fastest two completed laps measured **2.195 and 2.193 m/s** with Optical Motion Tracking, at about 99% median applied duty. On the tighter field we limit speed according to the route and controller settings. Two west-bay timing runs used a 40% duty ceiling and returned median onboard speeds of 0.645 and 0.639 m/s at a 0.90 m/s request. The clockwise rehearsal charged-pack demo used a 1.40 m/s route ceiling on a virtual sign layout. Onboard medians reached 1.29 and 1.23 m/s on laps two and three, after the first-lap observation stops. [Circle measurements](testing/drivetrain.md#sustained-speed-on-a-curve) · [Field results](testing/drivetrain.md#competition-speed-feedforward)

![Requested speed, ground speed from Camera 2 and applied motor duty on the circle test](figures/circle-v100-speed.svg)

*The vertical lines separate the four measurement laps. The subsequent finishing lap stopped about 2.71 m before the home point and is outside the sustained-speed comparison.*

## Front steering

At speed, the front wheels need to make small corrections promptly. At parking speed, they need enough lock to turn the car in the space available. Our earlier off-the-shelf steering assembly and larger servo took up space where we wanted the sensor tower, and the servo fell short of the speed and precision we wanted. We designed the knuckles, linkage and mounts together so we could check the full sweep below the scanner and keep the scanner low.

### Steering servo

The servo has to reach large wheel angles through a short linkage, with enough torque to move the tyres when the car is barely rolling. Our linkage uses about 75° of servo rotation from centre to full lock. We chose the compact **KST MR320 V2.0, 180° version** for the combination of travel, speed and torque. Its steel gears transmit the load and its magnetic position sensor measures the output angle without a sliding contact. The servo runs on our 8.4 V accessory rail. At the published 7.4 V speed rating, 75° takes about 0.10 s before allowing for tyre load and controller response.

| Servo | Torque at 7.4 V | Time per 60° at 7.4 V | Published travel |
| --- | ---: | ---: | --- |
| **KST MR320 V2.0, installed** | 5.5 kgf·cm | 0.080 s | ±90° at 1,000–2,000 µs |
| KST DS215MG V8.0 | 3.7 kgf·cm | 0.055 s | ±70° by default |
| KST X08H Plus V6.0 | 4.84 kgf·cm | 0.120 s | ±60° at 1,000–2,000 µs |

The catalogue comparison shows the trade-off at a common voltage. The DS215MG has the faster rating but less torque and less default travel than the MR320. The thin X08H would save space, but its published travel over the standard pulse range is shorter than the linkage uses. [MR320 specification](https://www.kst-servo-shop.de/KST-MR320-V2.0-1800-5.5kg.cmat7.4V/KST-1303) · [DS215MG datasheet](https://www.flyingtech.co.uk/wp-content/uploads/2025/06/DS215MG_V8.0Technical_Specifcation.pdf) · [X08H datasheet](https://www.kst-servo-shop.de/media/fe/ab/ed/1742553022/KST_0012_X08H_Plus_V6_X08_Plus_V6_DB_21_08_2024_de.pdf)

### Knuckles and tie rod

In a corner the inside front wheel follows a smaller circle than the outside wheel. To roll along its own circle without scrubbing sideways, the inside wheel has to turn farther. We used **positive Ackermann geometry** as the target. In an ideal low-speed turn, a line through each front wheel centre perpendicular to its rolling direction meets the extended rear axle at one point. That is the instantaneous centre of the turn. The midpoint of the rear axle is 104 mm behind the front axle and is the reference point we use to describe the car's motion.

The servo horn moves one steering knuckle, the pivoting part that carries the wheel, through a threaded ball-joint link. Adjusting that link sets straight ahead. The transverse tie rod couples the two knuckles. Its pivots sit 14 mm behind the kingpin line and slightly inboard of the kingpins, so the rod spans 88.13 mm between pivots across a 92 mm kingpin spacing. As the driven knuckle rotates, the fixed-length tie rod pulls or pushes the opposite steering arm through a different angle. We swept the assembly in CAD to check that both steering links and tyres clear the tower at full lock.

![Front steering assembly viewed from behind, with the servo horn, threaded link and knuckle visible](figures/front-steering-assembly.jpg)

*Front axle viewed from behind with the tower removed. The threaded link connects the servo horn to the steering arm. The CAD view below shows how the transverse tie rod connects the two knuckles.*

![Steering geometry showing the ideal turn centre on the rear axle and an underside CAD projection of both steering knuckles and the tie rod](figures/steering-kinematics.svg)

*The left view shows the Ackermann target. The right view projects the two knuckles and tie rod directly from the vehicle STEP in the neutral position. [Chassis and steering CAD](../models/#front-steering-parts) · [Linkage calculation](../models/#linkage-geometry)*

In the rigid-link calculation, wheel B reaches +32.9° when wheel A is at +30°. With A at −30°, B reaches −27.6°. The inside wheel therefore turns farther in both directions. The calculation isolates the linkage geometry. The servo link, joint play and tyre deformation affect the turn the real car makes on the mat.

### Turning on the mat

For path following, we describe the turn using the midpoint of the rear axle and one equivalent steerable wheel on the front centreline. The linkage supplies the different angles at the two actual front wheels. The steering command runs from −1 to +1, with the signs selecting opposite directions. Reverse tests on the mat gave rear-axle radii of 107.9 mm at −0.80 and 109.6 mm at +0.80, equivalent to circles about 216 and 219 mm across at the axle. The car settled slightly away from these calculated arcs. Modelling that endpoint offset improved the forecast more than adjusting the radius alone. [Measured arcs and forecasts](../models/simulink/parking-arc/)

The earlier workshop estimate of about 42 cm referred to the whole car's turn and used an undocumented measurement reference. We use a defined body envelope for clearance. With the measured radii and the body outline used by the parking planner, a full constant-radius turn would sweep a circle about 45 cm across. For a particular parking leg we place the outline at each sampled axle pose and measure its distance to the bay boundaries. This captures the risk of a nose corner swinging over a divider even while the axle remains clear. [Body clearance in the bay](testing/parallel-parking.md#comparing-onboard-and-optical-margins)

The wheel package has to leave the scan plane clear while putting enough rubber on the mat. We chose 43.2 × 14 mm tyres with about 0.6 mm of tread and drew our own rims around the hubs and bearings. The tyres are our only LEGO parts, supplied by the world-record holder for toy tyre production. [Guinness World Records](https://www.guinnessworldrecords.com/world-records/100909-largest-tyre-manufacture-per-annum)

## Bodywork

The bodywork has to protect the electronics from contact and help the Raspberry Pi sustain its processing rate. The Pi, converters and motor bridge release heat into a small space. When heat builds up around the Pi, it can reduce its clock speed just as the car needs timely perception and steering updates. We designed the shell and chassis together as an air duct. Air enters around the front wheel housings, passes over the Pi heatsink and power electronics, then the two rear fans draw it out through the underside.

With the fans running, we estimate one enclosure volume of air passes through the car about every **14 seconds**. The Pi reported no throttling after both west-bay timing runs, including one with additional vision and depth processing. We also used computational fluid dynamics to compare the flow around the shell and see where the sensor tower disturbed it. The streamlines below trace the external flow in that model.

![Simulated airflow around the robot's bodywork](figures/bodywork-airflow.png)

*External streamlines from the bodywork flow simulation. The chassis fans exhaust the internal cooling flow through the rear underside.*

We put the status lights on the shell so we can see them from outside the field. The white front strip can also light nearby traffic signs. Between runs we need access to the boards without reaching for a cable connector. Guides align the shell, magnets hold it down and spring contacts close the lighting circuit as it seats.

![Spring-contact connector beside the steering servo on the front edge of the chassis](figures/shell-light-contacts.jpg)

*The spring contacts meet as the shell seats on its guides.*

Under the scoring rules for the perpendicular-parking build, a car could earn full points in either orientation if its entire footprint finished inside the bay. We designed for a reverse entry that finished nose-out, perpendicular to the driving direction along the straight. The short shell was 192.31 mm long, leaving 7.69 mm of the nominal 200 mm bay depth before allowing for the rest of the car or any error in the final angle. Once lined up across the bay, we could reverse straight in and avoid a further steering transition between the barriers. [Short-shell drawing](../models/#short-shell-for-perpendicular-parking)

The International Final awards full parking points for a contained, parallel finish. The body width now governs the cross-bay fit at the finish, while the front and rear corners can swing wide on the way in. We check the outline through the whole turn, including the approach to the markers. [International rules, Appendix A](https://wro-association.org/wp-content/uploads/WRO-2026-Future-Engineers-Self-Driving-Cars-General-Rules.pdf#page=41) · [Measured parking clearances](testing/parallel-parking.md#comparing-onboard-and-optical-margins)

### Replaceable nose and test fixture mounts

The front sensor package needs a repeatable position, but it also needs to come apart quickly when we change a mount. The chassis plate ties together the axles, battery carrier and electronics. Replacing it means rebuilding much of the car. We printed the sensor nose separately and added a locating pin that seats in the chassis plate. We can change a mount or replace a damaged nose while keeping the front axle and the main chassis assembled. In one complete teardown and rebuild, we took the complete car down to individual parts and reassembled it in about **90 minutes**, including pauses for photographs. [Nose assembly drawing](../models/#complete-competition-vehicle)

![Printed chassis and separate sensor nose laid out on the bench](figures/nose-and-chassis-joint.jpg)

*The separately printed nose sits at the front of the chassis base. [Close-up of the locating pin and its mating feature](figures/nose-locating-pin.jpg)*

The chassis also has a front and rear mounting system for experimental setups. Mechanical features locate each attachment and magnets retain it. At the front we swapped fixtures for the floor-facing OTOS to vary its height above the mat without rebuilding the chassis. That let us compare how sensor height affected the reported distance on the same car. At the rear the guides locate a removable Optical Motion Tracking marker carrier. The cameras use its known offset to recover the rear-axle position. The carrier detaches with the rear drivetrain in place. [Floor-sensor height measurements](testing/localisation-development.md#choosing-the-floor-sensor-height) · [Marker geometry](tracking/README.md#field-geometry-and-markers)

![Annotated front height fixture and rear magnetic mounting points with the motor, differential and wheels installed](figures/experimental-fixture-mounts.jpg)

*The front fixture sets the height of the floor sensor. At the rear, the marker carrier seats at the two magnetic guides. [Marker carrier fitted to the car](figures/rear-tracking-marker-mount.jpg)*

[Continue in the journal · 2. Power distribution and sensor installation](../README.md#2-power-distribution-and-sensor-installation)
