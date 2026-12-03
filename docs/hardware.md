# 2. Power distribution and sensor installation

[Engineering journal · Contents](../README.md#journal-contents)

On a straight, the LiDAR tells us how far the car is from the side walls. That distance changes little as the car drives parallel to a wall, so a downward-facing Optical Tracking Odometry Sensor (OTOS) measures travel by tracking the texture of the mat. The LiDAR also gives us the direction to a traffic sign, called its bearing. The camera checks the colour in that part of its image. We chose a Raspberry Pi 5 with 8 GB of memory to process those streams, retain timestamped images and command the steering and drive through its hardware interfaces. The electronics have to keep doing that work while the motor accelerates, the steering changes direction and the car slows for parking. Those simultaneous loads shaped the power system.

## Power distribution

### Sizing the supply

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

### Selecting the battery packs

The battery voltage sets the supply to the motor bridge, so it matters alongside energy and current. The table compares the representative packs we considered. Energy is rated, and current capability depends on the particular cells, contacts and pack protection.

| Battery option | Voltage and rated energy | Current and charging | Fit and replacement |
| --- | --- | --- | --- |
| Two LP-E6-format lithium-ion packs in series | Up to 16.8 V fully charged, about 44 Wh for the pair | Same current flows through both packs. Integrated pack protection and separate LP-E6-format chargers. | Two rigid cases fit in low bays with fixed contacts. Each pack slides out from below. |
| Four-cell RC lithium-polymer pack | 14.8 V nominal, about 33 Wh | High discharge capability. The four cells need balance charging. | Flat pouch needs mechanical support and retention. Changing it means unplugging the main lead. |
| Four-cell 18650 lithium-ion pack | 14.8 V nominal, about 38 Wh | Discharge capability depends on the cells and protection circuit. Charging depends on the pack design. | Cell arrangement is flexible, with a holder or enclosure and a connector to design. |
| Twelve-cell RC nickel-metal hydride pack | 14.4 V nominal, about 43 Wh | Can supply high current and uses a dedicated NiMH charger. | Durable cells, with lower specific energy and a bulkier pack for the space available. |

We chose LP-E6-format packs for their capacity, integrated protection and standard case. We could source affordable spares and design the carrier around a common shape and contact layout. Two packs in series give up to 16.8 V and about 44 Wh of rated energy (2 × 22 Wh). At the earlier 22 W average, 44 Wh ÷ 22 W gives a nominal two hours. In our test sessions a charged pair usually gives us a little over two hours with acceptable driving performance. [Battery carrier and contact layout](../models/#battery-and-mainboard-carrier)

### Pack voltage and drive response

After about 2.5 hours of testing on one pair of packs, the car fell short of its speed targets. Before changing the controller, we repeated the same speed requests with freshly charged packs. Optical Motion Tracking measured 0.624–0.632 m/s with the first pair and 0.707–0.711 m/s with the charged pair at a 0.70 m/s request. Across the four matched trials at 0.70 and 0.90 m/s, median absolute speed error fell from **0.085 to 0.019 m/s**. With the earlier packs, the feedback correction reached its four-percentage-point limit for 59–94% of the steady samples while total duty stayed below its 75% ceiling. That is why we checked the packs before changing the gains. [Matched speed and duty traces](testing/drivetrain.md#battery-comparison)

During one Open test session we measured about **8.4 V per LP-E6 pack at the start and 6.6 V per pack at shutdown**, after roughly three hours with the Pi powered. From those endpoints and the recorded Pi uptime, we estimate that the two packs in series fell from about **15.1 to 14.3 V** over the 16 starts on the same layout. The settled clockwise duty rose from **71.2% to 76.0%** while the measured corner-entry speed fell by 0.07 m/s. The later runs spent 61–73% of their settled driving time at the duty ceiling. [Measured endpoints, estimate and matched Open runs](testing/current-field-results.md#pack-voltage-and-open-drive-response)

The battery packs feed the DRV8871 H-bridge through the main power switch. The bridge sets motor direction and applies the brake. Pulse-width modulation (PWM) controls how long it applies battery voltage to the 12 V motor in each cycle, saving the space and losses of a high-current converter. At the motor's maximum-efficiency point, Pololu specifies 1.2 A at 12 V, or 12 V × 1.2 A = 14.4 W of electrical input. Pololu extrapolates a stall current of 5.0 A at 12 V, and Texas Instruments rates the bridge chip for 3.6 A peak. [Pololu motor specifications](https://www.pololu.com/product/4841/specs) · [DRV8871 datasheet](https://www.ti.com/lit/ds/symlink/drv8871.pdf)

These are three different operating conditions. The 14.4 W figure is one point on the current motor's data sheet. At stall the current would be much higher if the motor received 12 V continuously. In our circuit the bridge regulates current according to its limit setting, and the motor controller applies a separate duty ceiling. The battery sees the switched motor branch alongside the two regulated supplies. The chip's peak rating describes the bridge, while the matched drive comparison shows how pack condition affects speed control on the assembled car.

## Custom main board

Loose wiring made it easy to try modules on the prototype. Once we had chosen them, it made the car harder to service. Removing the Pi disturbed several connections, and the harness competed for the same space as the steering and sensor tower. We moved power distribution onto a four-layer mainboard that holds the converters, motor bridge, inertial sensor and plugs in fixed positions. We designed and assembled the mainboard and had the printed circuit board manufactured externally.

All three branches draw power from the battery packs through one main power switch. Closing it powers the car as required by WRO rule 9.10. The motor bridge receives battery voltage, the 5.1 V converter feeds the Pi and LiDAR, and the 8.4 V converter supplies the servo and fans. The servo can draw a short burst of current when it changes direction. Its own converter keeps that burst off the 5.1 V regulator that powers the Pi and LiDAR. [WRO general rules, §9.10](https://wro-association.org/wp-content/uploads/WRO-2026-Future-Engineers-Self-Driving-Cars-General-Rules.pdf#page=17)

![Power distribution from the series battery packs through the main power switch to the motor driver and the two converters, including the Pi header, LiDAR, camera, depth modules, 3.3 V sensors, servo and fans](../schemes/competition-power-flow.svg)

*Power paths through the mainboard. The Pi receives 5.1 V at physical header pins 2 and 4. The board label `6VSRV` identifies the 8.4 V output. [Schematic and connector pinout](../schemes/#board-connections-and-software-settings)*

The original 48 W budget guided the pack choice. For the current car, the table below gives the design allowances at each converter output, including the two USB depth modules. The drive bridge draws directly from the battery and regulates motor current separately. [Depth-module supply specification](https://wiki.dfrobot.com/sen0581/)

| Converter | Output load used for sizing | Rating margin |
| --- | --- | --- |
| 5.1 V logic, rated 5 A | 3.0 A for the Pi, 0.8 A for LiDAR startup and 0.5 A of supply allowance per USB depth module. Total **4.8 A**, about 24.5 W at the output. | 0.2 A above the combined allowance |
| 8.4 V steering and cooling, rated 3 A | 1.4 A for the servo near peak load and 0.25 A per fan. Total **1.9 A**, about 16 W at the output. | 1.1 A above the combined allowance |

During the Open discharge session, all 16 logged drives reached the third-lap stop. The start clocks and recorded uptimes were consistent with one Pi boot, and the median LiDAR arrival rate during navigation was 15.3 sweeps/s in every drive. [Open continuity records](testing/field-evidence/#open-power-session-continuity)

| Mainboard top before module installation | Mainboard underside before module installation |
| --- | --- |
| ![M01 mainboard with the GPIO headers and edge connectors visible before fitting the plug-in modules](figures/mainboard-before-modules-top.jpg) | ![Underside of the M01 mainboard showing the header joints and battery contacts before fitting the carrier](figures/mainboard-before-modules-bottom.jpg) |

*The M01 mainboard before fitting the converters, Pi and printed battery carrier. The GPIO bridge mates with the headers on top. The two spring-contact blocks under the board project into the battery bays once the carrier is fitted.*

| Upper side of the mainboard | Battery carrier and underside converter |
| --- | --- |
| ![Raspberry Pi, GPIO bridge and converter on the populated upper side of the mainboard](figures/mainboard-top.jpg) | ![The two battery bays and the underside converter on the populated mainboard](figures/mainboard-bottom.jpg) |

*Populated mainboard from above and below. The underside view shows the battery bays and the contact pins at the centre divider.*

### Battery carrier and service access

The LiDAR and camera tower, the nose, the rear drivetrain, and the mainboard with its battery carrier mount to the same chassis plate as separate assemblies. We can service the nose, which carries the two SEN0581 depth modules and floor-facing OTOS, without taking apart the tower or drivetrain. The Pi has its own mechanical support. A small bridge board connects its GPIO header to the mainboard, so we can lift the Pi out with the sensor and actuator harnesses still connected to the mainboard.

We soldered the battery contact pins directly to the mainboard. They project through the printed carrier into the two battery bays. Each pack slides in from underneath, meets the pins and clicks into its latch. We can swap packs without unplugging a lead or removing another assembly. [Carrier drawing and CAD](../models/#battery-and-mainboard-carrier)

### Hardware PWM

We chose Ubuntu 24.04 so we could use ROS 2 and the LiDAR driver. We still needed four hardware pulse-width modulation (PWM) outputs for the mainboard. The steering servo reads its position from pulse width, and each cycle of the motor signal lasts just 50 µs. We wanted the Pi's I/O hardware to generate those pulses while Linux schedules camera, LiDAR and control work. We tried community overlays on our installation and none gave us working outputs. We also tried a Python package that claimed hardware PWM support and found that it generated the pulses in software. We kept Ubuntu and implemented the hardware path ourselves.

Our device-tree overlay tells Linux at boot to enable the Pi 5's RP1 PWM controller and route its four channels to GPIO12, 13, 18 and 19. A startup service makes the channels available to the robot application. Our Python driver configures the individual periods and sets the pulse width or duty through Linux's PWM interface. The RP1 generates every pulse and keeps the programmed setting between software updates. Channel 0 commands the steering servo at **50 Hz**, channel 1 dims the front light at **1 kHz**, and channels 2 and 3 feed the two DRV8871 motor inputs at **20 kHz**. [Overlay and startup setup](../config/pi5/#boot-configuration-and-pwm) · [Competition PWM driver](../src/competition/src/prod/robot_core/hw_pwm.py#L311-L408)

The RP1 keeps generating pulses at the configured frequency. A new speed command changes the duty only after the control program writes it to Linux's PWM interface. In one driven parking approach, we matched 152 motor writes to the control tick that requested them. The median from tick start to the completed Linux write was **1.99 ms**, and the 95th percentile was **5.12 ms**. We use that software trace to separate command delivery from the car's subsequent movement. [Motor-write timing trace](testing/control-timing.md#motor-writes-during-a-parking-approach)

### Running the sensors under load

The Pi has to keep processing sensor data while the motor and steering are working. We drove the same course twice to see how much extra perception work the installed computer could handle on the move. In the second run it processed recorded colour images at 37.5 frames/s and depth data at 25 pairs/s. Both runs completed three laps and parked. Lap time changed from 31.30 to 31.37 s. We also measured how old the route plan was when the steering process read it. In 95% of sampled checks, the plan was at most **20.1 ms** old in the first run and **21.2 ms** old in the second. The drive controller kept receiving valid commands before its 60 ms timeout in both runs. [Moving-car test and timing traces](testing/international-integration.md#timing-on-the-moving-car)

## Seeing the field

A traffic sign has to stand out from neighbouring returns before the planner can choose how to pass it. Seen head-on from 2 m, a 50 mm sign covers only 1.43° of the scan. We need several samples across that angle and a fresh view soon enough to act on it. Spinning the scanner faster reduces the wait for the next sweep. At a fixed number of measurements per second, it also increases the angle between samples, so fewer beams strike the sign. We looked for a high sample rate, enough return from the black walls, and a low housing that would fit beneath the camera and still scan the standard signs and bay barriers.

### Selecting the LiDAR

The dark field walls also matter. The car depends on them for position corrections, including when it sees a wall at a shallow angle in a corner. We chose the Slamtec RPLIDAR S3 because it provides enough angular samples at 15 sweeps/s and fits above the front steering. It measures the time for a laser pulse to travel to a surface and back. Its specified range of up to 15 m at 10% reflectivity helped us compare scanners for dark surfaces. We then checked the returns at the angles the car actually sees while turning and parking.

| Scanner considered | Manufacturer scan specification | Consequence for our layout |
| --- | --- | --- |
| [RPLIDAR S3](https://www.slamtec.com/en/s3/spec) | Direct time of flight, 32,000 samples/s, 10–20 revolutions/s | The 55.6 mm square body fits under the camera. We selected 15 revolutions/s for the installed scanner. |
| [RPLIDAR S2](https://www.slamtec.com/en/s2/spec) | Direct time of flight, 32,000 samples/s, 10 revolutions/s typical | Similar sample throughput. At its typical scan rate, successive observations in one direction are 100 ms apart. The larger housing also takes more space at the front axle. |
| [RPLIDAR A2](https://www.slamtec.com/en/lidar/a2spec) | Triangulation, 8,000 or 16,000 samples/s by variant, 10 revolutions/s typical and up to 15 specified | Covers the field in range, but offers fewer samples per revolution at a comparable scan rate. The 76 mm body is wider than the S3. |

The Pi receives about **15 sweeps/s**. Each sweep contains 2,160 angular bins, one range entry for every 0.167° of rotation. In a stationary check of 23 sweeps, we measured 15.01 sweeps/s and counted 1,619–1,679 in-range returns per sweep. At 2 m, a 50 mm face viewed head-on spans about nine bins, with roughly 5.8 mm between samples. A face viewed at an angle spans fewer bins, and individual bins can lack a usable return. [Installed scan delivery](testing/data/stationary-sensors-2026-11-23.json)

At 1 m/s the car travels about 67 mm during the 67 ms the LiDAR takes to complete one sweep at 15 Hz. The scanner measures one direction at a time, so returns near the end come from a different position than returns near the start. In a corner, the car also changes heading during the sweep. If we plot all the ranges using a single scanner position and a single car heading, a straight wall can appear tilted and two parallel walls can appear the wrong distance apart.

We correct this distortion by **deskewing** the sweep. We use the floor sensor's travel and heading measurements to estimate the scanner's position and orientation at the time of each return. From that position and orientation, we convert the return's measured distance and bearing into a point on the field map. We then fit wall lines to the corrected points.

![Timeline from the first to the last beam of a 15 Hz LiDAR sweep, with the midpoint marked](figures/lidar-sweep-clock.svg)

*In the midpoint estimator, we date the fitted walls at the sweep midpoint. The result is available after the last beam arrives and the fit finishes.*

Across 479 sweeps from six recordings, deskewing reduced the 95th-percentile error in the measured distance between opposite walls from **45.4 to 13.0 mm**. That comparison tests the shape of the sweep. We use the field cameras in a separate test to check where the car is on the mat. [Beam-time comparison](testing/lidar-motion.md)

While checking parking positions, we saw straight walls appear bowed even when the car was stationary. We compared the wall position inferred from beams that hit it at different angles. When the car was about 290 mm from the wall, beams within 6° of head-on placed it a median of 2.7 mm too close. At 45°–55° on the measured side, that error rose to 69.7 mm. We tested a correction for this angle-dependent error. It reduced the 95th-percentile position disagreement from 26.2 to 13.9 mm on runs left out of the fit. When we left out entire regions of the field, both methods gave 26.2 mm. We kept it experimental because the improvement disappeared when we tested it on wall regions excluded from the fit. [Stationary wall measurements and fit comparison](testing/lidar-wall-response.md)

### Selecting and placing the camera

The LiDAR already gives us a bearing. We need the camera to resolve the colour at that bearing even when the sign is beside the car. We mount one fisheye camera facing straight up. It needs a lens wide enough to see the horizon in every direction, with enough pixels in that part of the image to read the colour of a small sign. The other requirement was practical. We needed timestamped frames from the Pi 5 under Ubuntu and a lens mount that we could adapt without changing the capture pipeline.

| Camera option | Fit for the upward-facing mount |
| --- | --- |
| [Waveshare IMX219-200](https://docs.waveshare.com/IMX219-X-Camera#specifications) | Compact board with replaceable optics. The holder can be adapted for our lens, and we verified the IMX219 on the installed Ubuntu camera pipeline. |
| [Raspberry Pi Camera Module 3 Wide](https://www.raspberrypi.com/products/camera-module-3/) | Compact autofocus camera with a 120° diagonal field of view. The supplied optics cannot see the horizon when the camera points straight up. |
| [Raspberry Pi High Quality Camera, M12](https://www.raspberrypi.com/products/raspberry-pi-high-quality-camera/?variant=raspberry-pi-hq-camera-m12-mount) | Interchangeable lenses, with a larger board and a specified lens back-focus range starting at 2.6 mm. That mount does not suit our 2 mm back-focus lens as supplied. |

The two alternatives are catalogue comparisons. We needed to bring up the Pi 5's Camera Serial Interface (CSI) on the same Ubuntu installation as the LiDAR. We built Raspberry Pi's libcamera from source with the Pi 5 image-processing pipeline and Python bindings, and verified capture on the IMX219 before changing the optics. The camera manager uses the timestamp from that pipeline to index its rolling frame buffer. This lets a sign query find the frame closest to the time of the LiDAR observation even if the query runs later. [Camera build](../config/pi5/#camera-libraries)

We shortened the threaded M12 holder from 12 to 9 mm so the Arducam LN010 fisheye lens sits close enough to the sensor. The carrier plate locates the board so that the lens stays over the LiDAR axis when we reassemble the tower. In the resulting image, horizontal directions form a ring and the upward view falls near the centre. A small shield reduces the light from overhead fixtures entering through that centre. At the rear the shark fin can enter the view, so the colour query excludes bearings within 30° of straight rearward. [Holder, carrier and mounting pattern](../models/#camera-carrier-and-pcb-frame)

With the two sensors on a common axis, the horizontal bearing from the scanner identifies an angle around the image ring. We calibrate the difference between their zero angles with the car stationary. The recorded configuration adds 178.4° to the LiDAR bearing. The patch is the small area of the image we test for colour. We use the LiDAR range to size it because a sign occupies fewer pixels as it gets farther away. In one run, a range of 0.976 m gave a patch 2.27° wide. A sideways offset of just 20 mm at that range would shift the bearing by about 1.17°, roughly half the patch width. That is why the mount matters as much as the angular calibration. [Recorded sector and pixel mask](testing/obstacle-decision.md#recorded-red-pillar) · [Alignment procedure](operations/calibration-and-test-suites.md#camera-and-lidar-alignment)

The sign moves around the image ring as the car turns. Applying a LiDAR bearing to a frame from a different time can therefore put the patch on the background. We select the saved frame closest to the LiDAR observation time and check how far apart they are. Within the patch, we compare hue, the relative strength of the red and green channels, and the red–green coordinate in the Lab colour space. Using several colour tests helps when bright illumination makes hue alone ambiguous. In the recorded run, the first query had only 10 usable pixels out of 79 and needed 20 to return a colour. The map kept the sign's location while the car collected more observations. [Recorded sequence from detection to passing side](driving-strategy.md#from-bearing-to-passing-side)

![Onboard fisheye debug image showing the ring and a red-pillar query](figures/pillar-classification-frame.png)

*Onboard fisheye debug frame from a separate recording. The red ray marks the part of the ring queried for colour. The numerical example above comes from its own query log.*

### Adding depth below the scan plane

The S3 gives us distances in one horizontal plane. Its beam can pass above a low sign, and if it hits a taller sign it measures distance at only one height. We use the S3 to locate walls and standard signs. To distinguish sign heights, we need a forward-facing sensor that measures distance at several vertical positions on the same face. We compared a higher-resolution USB depth camera, the Synexens CS20, with compact time-of-flight modules that fit much closer to the front axle. The CS20 gave finer sampling on paper. Its recorded reference-calibration failures made the delivered depths hard to trust, and a wider camera would have been harder to package in the nose. [Depth alternatives and bench results](driving-strategy.md#measuring-the-height-of-a-sign)

The nose carries two outward-facing **DFRobot SEN0581** modules to cover both sides of the approach. Each outputs 100 × 100 depth images. In the installation check, the right module delivered about 17.5 frames/s over USB with its display off and 8.5 frames/s with the display on. We used USB-only mode for recording. The 90 s preview gave **1,561 valid packets** with a maximum host arrival gap of about 61 ms, while the Pi continued receiving the LiDAR, colour camera and primary floor sensor. [Depth and simultaneous sensor delivery](testing/data/stationary-sensors-2026-11-23.json)

## Measuring motion

At 15 sweeps/s, a new view from the LiDAR takes about 67 ms. We need to steer and estimate motion within that interval, including along a wall whose distance hardly changes. A shaft encoder reports wheel rotation, so wheelspin can look like forward travel. A gyroscope can fill in the turn angle between sweeps, but it cannot measure distance on a straight. We chose the **SparkFun OTOS** because its downward-facing optical chip tracks the texture of the mat and its built-in inertial sensor measures rotation. At about 150 reads/s, the Pi gets a motion update roughly every 7 ms. [SparkFun hardware reference](https://docs.sparkfun.com/SparkFun_Optical_Tracking_Odometry_Sensor/hardware_overview/)

We found that the sensor could undercount travel even when reads arrived on time. To isolate the optics, we kept the same module, orientation and mat and changed the sensor-window height with the detachable front fixture. The field cameras gave us an independent displacement comparison through Optical Motion Tracking.

| Window above the mat | Median endpoint disagreement | 95th percentile |
| --- | ---: | ---: |
| 10 mm | 85 mm | 581 mm |
| 14 mm | 53 mm | 244 mm |
| 20 mm | 9 mm | 20 mm |

Those figures use **18 matched straight legs** at each height. The Pi read the sensor at nearly 150 Hz at all three heights, even where the sensor missed much of the travel. On a 1.10 m-radius turn at 1.55–1.75 m/s, the sensor reported less than 80% of the camera-measured travel in 30 of 77 windows at 27 mm and in none of 75 at 20 mm. We kept the 20 mm height for this mat. At higher speeds we still had to detect under-reading and coast or continue briefly on the qualified heading and LiDAR estimate. [Straight and turning measurements](testing/localisation-development.md#choosing-the-floor-sensor-height)

The floor sensor measures motion at a point near the front axle. During a turn that point sweeps sideways relative to the rear-axle midpoint used by the planner. We use the measured rotation and the sensor's position and angle to express its readings at the rear axle. The calibration used in the west-bay field tests places the tracking point 157.7 mm forward and 16.1 mm to the right of the rear-axle midpoint. [Driven calibration](../src/competition/tools/measurement/profiles/otos-spare-h20-r180-straight-cal-v50.json)

In a stationary check of the revised nose, the relocated primary sensor returned data with its window 20 mm above the mat. We measured the board centre at 146.1 mm forward and 13.6 mm right of the rear-axle midpoint to record the installation. For the motion calculation we calibrate where the optics track the mat and the direction of the sensor's measurement axes. The secondary board mirrors the primary across the centreline and reads a different strip of the mat. Both boards have the same fixed I²C address, so separate buses let the Pi identify them and keep each sensor independently accessible. [Stationary installation record](testing/data/stationary-sensors-2026-11-23.json) · [How we combine the readings](architecture.md#two-floor-sensors-at-one-reference-point)

![Chassis with the LiDAR tower removed, exposing the red OTOS board beside the front wheel](figures/otos-installation.jpg)

*The tower is removed to expose the floor sensor beside the front wheel and the opening through which it reads the mat.*

### Choosing which motion readings to trust

With the original motor, our controller used the motor encoder for creep and as a fallback. For requests of 0.20 m/s or more it could use filtered OTOS speed when the reading was no older than 80 ms. When we fitted the Pololu, we recalibrated the relationship between encoder counts and distance. We then found a cost to processing the encoder edges on the Pi. In four straight legs at the same duty, the floor-sensor read rate fell to **93–99 Hz** with encoder acquisition running and recovered to about **150 Hz** with it disabled. In 95% of the sensor transactions, the data transfer itself took about half a millisecond or less. The longer gap came after a completed transfer, before the software could start the next read. We disabled edge acquisition in the encoder-off field build so the motion loop could get timely floor readings. [Original speed-feedback selection](../src/previous-version/src/prod/robot_core/drivebase.py#L1294) · [Encoder on/off measurements](testing/otos.md#read-rate)

The Drive/Brake controller uses the speed reported by the floor sensor when the readings pass its consistency checks. During a short gap it can use a speed estimate from the other usable onboard motion data. It brakes if it has no reliable speed to control against. We check the floor position increments against the reported velocity because the module can report small apparent speeds even when its position registers stay fixed. The mainboard also carries a separate BNO085 inertial measurement unit. The encoder-off field build uses the floor module's gyro in its localisation path. The BNO085 responded on the bus during the stationary installation check. [Near-rest sensor records](testing/otos.md#checking-motion-near-rest)

### Recording the sensors on the moving car

Full-resolution images are useful when we need to inspect a small sign during a pause. Logging every image at that size puts work on the same computer that has to keep steering. In the first observation-hold recording we used 512 × 512 frames during travel and 1,100 × 1,100 at the four observation holds. The camera ran at 15 frames/s. Between the first drive command and the parked state, it retained 532 frames alongside 5,314 OTOS reads and 532 LiDAR sweeps. Each verified hold had seven or eight full-size images and nine depth packets received during rest.

The later `e9e52` rehearsal ran the onboard camera at 30 frames/s. Its full capture retained 1,537 camera frames, including 195 full-size frames in the hold windows, and 119 depth packets around those holds. The native recorder reported no drops for the 5,595 OTOS reads and 613 LiDAR sweeps. The depth stream's frame numbers skipped or changed unexpectedly 57 times. The rehearsal captured all four onboard streams during a route with virtual signs and bay dividers, using onboard localisation. [Recording timings and counts](testing/data/sensor-recording-2026-11-24.json)

## Build references

The [vehicle bill of materials](components.md) identifies the hardware and the [assembly guide](operations/chassis-assembly.md#electronics-and-sensors) shows how the sensors and board fit into the car. The [electrical reference](../schemes/#wiring-checks-on-the-assembled-board) gives the interface and supply checks. The [drivetrain and sensor tests](testing/README.md) identify the configurations behind each measurement.

[Continue in the journal · 3. Onboard software and localisation](../README.md#3-onboard-software-and-localisation)
