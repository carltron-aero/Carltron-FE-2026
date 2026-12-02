# Vehicle bill of materials

[Engineering journal · Contents](../README.md#journal-contents)

This inventory follows the international bodywork and replacement-motor build. The quantities are for one car. For board manufacture, the [mainboard BOM](../schemes/maincarl/bom.csv) gives the individual component designators, footprints and supplier part numbers. The wiring drawings show which components receive battery voltage and which use a regulated supply. The assembly chapter shows how the parts fit together. [Power rails](../schemes/#power-rails) · [Assembly](operations/chassis-assembly.md)

For a rebuild, use the [complete STEP assembly](../models/#complete-competition-vehicle) to identify which side of the car each printed part fits. Use the parts list below for drivetrain, electrical and sensor purchasing, and the PCB parts list for a bare board. The lengths of the chassis fasteners depend on the joint and the available head clearance.

## Electronics, sensors and power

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
| Mainboard | 1 | Team-designed four-layer PCB. [Board fabrication and parts files](../schemes/#board-design-files) |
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

## Chassis, steering and drivetrain

| Part | Qty | Model, material or fabrication reference |
| --- | ---: | --- |
| Main chassis | 1 | [Team-designed PLA chassis](../models/#main-chassis) |
| Battery and mainboard carrier | 1 | [PLA carrier](../models/#battery-and-mainboard-carrier) |
| Sensor tower | 1 assembly | [Scanner support, lower surround and upper camera cover](../models/#sensor-tower) |
| Camera PCB mounting parts | 1 each | [Carrier plate and PCB frame](../models/#camera-carrier-and-pcb-frame) |
| Lens holder | 1 | [Short M12 holder](../models/#short-m12-lens-holder) |
| Fan carrier | 1 | [Printed rear carrier](../models/#rear-mounts-and-cooling) |
| Rear drive supports | 1 pair | [Motor-side cradle and opposite bearing support](../models/#rear-mounts-and-cooling) |
| International bodywork | 1 assembly | [Current shell and separate front nose with locating pin](../models/#complete-competition-vehicle) |
| Motor pinion | 1 | 21 teeth, opposed helical teeth, PETG-CF. [Gear files](../models/#drivetrain-gears) |
| Limited-slip ball differential centre gear | 1 | 60 teeth, double-helical PETG-CF gear with twelve steel-ball seats |
| Differential clutch plates | 2 | One plate for each axle half, with adjustable clamp preload across the pair |
| Differential balls | 12 | Steel balls matched to the clutch plates and the Ø3.46 mm bores in the printed centre gear. [Gear model](../models/#drivetrain-gears) |
| Rear differential axle | 1 | TS05042 split-axle assembly |
| Bearings | 4 | MR105ZZ |
| Bearings | 2 | SCY 16101 |
| Steering knuckles | 2 | [Printed side A and side B parts](../models/#front-steering-parts) |
| Transverse steering link | 1 | Printed tie rod joining the two knuckles |
| Adjustable servo link | 1 | Metal ball-joint link from the servo horn to the knuckle |
| Front wheel hubs | 2 | RC steering hubs |
| Wheel rims | 4 | [Printed front and rear parts](../models/#wheel-rims), one per side of each axle |
| Tyres | 4 | LEGO 30699, 43.2 × 14 mm |
| Shell magnets | 8 | Round, 10 mm diameter × 2 mm thick |
| Countersunk screws | By joint | M1.4–M2.5 and M3 are recorded. Fit length and head clearance against the mating parts. |

## Earlier and experimental configurations

The perpendicular-parking build used the original 12 V 25GA-371 encoder gearmotor, listed at 1,000 rpm, and the [short shell for perpendicular parking](../models/#short-shell-for-perpendicular-parking). Use the [drivetrain comparison](testing/drivetrain.md) to match each speed curve and encoder calibration to its motor.

The west-bay timing drives used the current motor and the single floor-sensor mount. The current nose houses two [depth modules](driving-strategy.md#measuring-the-height-of-a-sign) and a mirrored pair of floor sensors. The detachable height fixtures and Optical Motion Tracking marker carrier attach to the car's [mounting points for experiments](mobility.md#replaceable-nose-and-test-fixture-mounts).

[Continue in the journal · Appendix A. Annotated control source](../README.md#appendix-a-annotated-control-source)
