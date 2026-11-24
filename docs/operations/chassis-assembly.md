# 11. Chassis assembly

[Engineering journal · Contents](../../README.md#journal-contents)

We build the car in the order in which we can still inspect each moving joint. With the shell and tower off, we can turn the rear gears through a full revolution and move the steering linkage by hand. We then fit the battery carrier and mainboard between the axles and install the tower above the front steering. A linkage that moved freely on the bare chassis can still touch the tower at full lock, so we repeat that check on the assembled car.

Before dismantling a mount, identify the calibration that belongs to it. Changing the servo link can shift straight-ahead steering. Moving the floor sensor changes how far it travels relative to the rear axle in a turn. Rotating the camera changes which ring pixels correspond to a LiDAR bearing. The checks below follow those mechanical relationships through reassembly.

![Team Carltron's printed frame and bodywork alongside the rims, steering knuckles, fan carrier and differential centre gear](../figures/printed-parts.jpg)

*Below the main frame are the two steering knuckles and their transverse link. The purple part in the shell opening is the centre gear that holds the twelve differential balls.*

Use the [vehicle bill of materials](../components.md) to identify the parts for each assembly and the [mechanical downloads](../../models/) for the fabricated pieces. Check the fit of the [rear motor and bearing supports](../../models/#rear-mounts-and-cooling) before fixing the pinion position. The camera uses a two-screw [short lens holder](../../models/#short-m12-lens-holder) and two printed pieces that locate its PCB over the LiDAR.

| Assembly | Where to identify it | What to check when refitting it |
| --- | --- | --- |
| Rear drivetrain | Motor, pinion and split axle behind the battery carrier. [Assembly photograph](../figures/rear-drive-module-november.jpg) | The two helices mesh across their faces and turn without tight spots. |
| Steering linkage | KST servo, short adjustable link and transverse tie rod under the tower. [Assembly photograph](../figures/front-steering-assembly.jpg) | Straight ahead matches servo centre and both wheels clear the tower at full lock. |
| Power and compute | Battery carrier beneath the mainboard and Pi. [Bottom view](../figures/mainboard-bottom.jpg) | Both packs slide onto their contacts and latch. The logic and servo rails reach the intended voltage. |
| Tower and detachable nose | Upward lens above the LiDAR, paired floor sensors and depth modules in the nose. [Vehicle STEP](../../models/#complete-competition-vehicle) | The lens remains above the LiDAR axis, the nose locating pin seats and both floor sensors see the mat. |

For the long shell, our upright print project uses PLA with a 0.4 mm nozzle, 0.12 mm layers, a 0.20 mm first layer, two walls and five top and bottom layers. It uses 15% gyroid infill, automatic tree supports and an automatic brim. These settings belong to the approximately 231 mm shell. The shorter shell has its own model. [Complete vehicle STEP](../../models/#complete-competition-vehicle) · [Short shell](../../models/#short-shell-for-perpendicular-parking)

## Rear axle

1. Seat the steel balls in the twelve pockets of the centre gear. Fit one drive plate to each side of the ball ring and align the plates with the respective halves of the TS05042 axle. With the centre gear held still, turn one axle half by hand and check that the other can turn in the opposite direction. Turn the centre gear to check that both sides can be driven through the plates.
2. Fit the rear axle and motor to the [cradle and opposite bearing support](../../models/#rear-mounts-and-cooling) for the matching chassis version. Fit the [21-tooth pinion and 60-tooth differential gear](../../models/#drivetrain-gears) so the two helical sections engage across the gear faces. With the batteries removed, turn the drivetrain by hand through a full gear revolution and check for tight spots or contact with the chassis.
3. Fit the [rear rims](../../models/#wheel-rims) and tyres. Match the rim to its axle side. Check that the wheel mounts are secure and that the tyres clear the chassis and wiring. A loose wheel mount can let the car travel farther or change heading during braking. We isolated that fault before repeating the [later braking comparison](../testing/drivetrain.md#braking-tests).

![Steel balls seated around the centre gear](../figures/ball-differential.jpg)

*Differential with one drive plate removed.*

![Rear wheel, centre gear and motor pinion installed](../figures/assembled-drivetrain.jpg)

*Motor pinion and assembled differential.*

## Front axle

1. Fit the two knuckles, which carry the front wheels, at the chassis pivots. Attach the printed rod between their steering arms so the two wheels steer together. The pivots are 92 mm apart in the model. The CAD shows which arm goes on each side. [Chassis parts and top view](../../models/#main-chassis)
2. Fit the hubs, front rims and tyres. Connect the KST MR320 servo's output arm to one knuckle using the separate adjustable ball-joint link. Its attachment point is visible beside the servo in the photograph. [Front rim models](../../models/#wheel-rims)
3. Check the linkage by hand with the servo link detached. After the electrical checks, match the mechanical straight-ahead position to the [servo centre calibration](calibration-and-test-suites.md#steering-centre-calibration). Check travel in both directions with the wheels lifted and the tower fitted. The servo link, transverse link and tyres all need clearance at full steering.

![Front axle with the KST servo and the adjustable metal link to the steering arm exposed](../figures/front-steering-assembly.jpg)

*Front axle with the sensor tower removed. The threaded ball-joint link is visible beside the servo.*

## Electronics and sensors

1. Mount the floor-facing OTOS over its opening while the front of the chassis is accessible. With the car resting on its tyres, measure **20 mm from the optical window to the mat** and confirm the opening is clear. The [mounting-height tests](../testing/localisation-development.md#choosing-the-floor-sensor-height) explain this dimension. The [recorded mount profile](../testing/field-2225a/record.json) identifies the offsets for the replacement sensor. The [original sensor settings](calibration-and-test-suites.md#floor-odometry-for-the-validation-build) belong to the corresponding installation. If the position or orientation changes, measure the new offsets and recalibrate.
2. Fit the [battery carrier](../../models/#battery-and-mainboard-carrier) and populated mainboard as shown in the underside photograph. Align the contact pins with the two bay guides at the centre divider. Mate the Pi to the board through the GPIO bridge. Leave the packs out while connecting the motor, steering servo, fans and switches. The [electrical reference](../../schemes/#board-connections-and-software-settings) gives contact order as viewed from the board. Check connector orientation and the fitted converter outputs before connecting the Pi, servo or sensors.
3. Fit the [scanner support and lower tower surround](../../models/#sensor-tower) at the front of the chassis. Seat the LiDAR so its rotating head clears the surround.
4. Align the [carrier plate and PCB frame](../../models/#camera-carrier-and-pcb-frame) at their four mounting holes. Seat the camera with the lens facing straight up. Looking down from above, its centre should coincide with the LiDAR's rotation axis. Route the ribbon through the shark fin to the Pi, clear of the steering and scanner. Fit the upper cover and check that it leaves the lens aperture clear. After reassembly, run the [stationary ring alignment check](calibration-and-test-suites.md#camera-and-lidar-alignment).

The four carrier joints sit on 21.0 × 13.5 mm centres. The frame has 2.0 mm through-holes and the plate has 1.28 mm pilot bores. The short lens holder uses a separate pair of 1.8 mm bores, 20.0 mm apart. On replacement printed parts, check the screw engagement and clearance to the PCB before tightening. [Carrier geometry](../../models/june-sensor-tower/camera-mount-meshes.json) · [Lens holder geometry](../../models/june-sensor-tower/short-m12-lens-holder.json)

![Battery contact pins, pack carriers and lower mainboard converter](../figures/mainboard-bottom.jpg)

*Battery bays and lower converter.*

![Dimensioned underside and rear elevation of the two-bay battery and mainboard carrier](../figures/competition-battery-carrier.svg)

*The 125.0 mm carrier spans the chassis. Access to the two packs is from below, while the mainboard is supported above them. [Carrier CAD and mounting details](../../models/#battery-and-mainboard-carrier)*

![Upward-facing fisheye camera mounted above the LiDAR](../figures/concentric-sensors.jpg)

*Camera and scanner on the same axis.*

## Nose and bodywork

Fit the nose to the chassis base by seating its locating pin in the matching opening. The pin returns the nose to the same position when that part is replaced. Fit the shell after the wiring and linkage checks. Confirm that the guides seat, the magnetic spring contacts meet without trapping wires, and the steering still clears the bodywork at both limits. [Vehicle CAD and projections](../../models/#complete-competition-vehicle)

| Chassis and detachable nose | Locating joint |
| --- | --- |
| ![Printed chassis base and detachable nose set out before assembly](../figures/nose-and-chassis-joint.jpg) | ![Detail of the printed nose locating pin and corresponding feature in the chassis base](../figures/nose-locating-pin.jpg) |

*The left view shows where the nose meets the chassis. The close-up shows the pin and the opening that locate the joint.*

The international nose houses the two depth modules and the mirrored OTOS pair. Keep both optical windows clear and check their height with the car on its tyres. The primary stays on the main I²C bus and the secondary connects to its own adapter. [Floor-sensor placement](../hardware.md#measuring-motion) · [Secondary OTOS wiring](../../config/pi5/#second-otos)

## First powered checks

Use the [board parts list](../../schemes/#board-design-files) and [wiring checks](../../schemes/#wiring-checks-on-the-assembled-board) to trace each connection from the board to its device. Leave the motor and servo disconnected during the [sensor preview](../setup.md#checking-the-sensors-before-driving). The LiDAR map should update, the camera should show the ring, and the OTOS pose should respond when you move the car by hand. Check the physical start switch in the same preview before reconnecting either actuator.

After the sensor checks, stop the preview and power down before connecting the motor and servo. On a raised chassis, use the drive and steering checks for the installed profile. With the [original-motor application](../setup.md#running-the-original-motor-application), confirm that a forward command turns the wheels forwards and the logged encoder speed has the same sign. The [west-bay competition configuration](../setup.md#competition-configuration) uses onboard optical speed and disables encoder acquisition. Check both steering limits with the tower and shell fitted. Use the [steering and drive calibrations](calibration-and-test-suites.md) for subsequent checks on the mat. Repeat the [camera ring alignment](calibration-and-test-suites.md#camera-and-lidar-alignment) after disturbing the camera, lens holder or scanner.

[Continue in the journal · 12. Software installation and startup](../../README.md#12-software-installation-and-startup)
