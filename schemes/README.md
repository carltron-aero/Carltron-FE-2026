# Mainboard and wiring

The four-layer mainboard connects the battery contacts beneath the chassis to the drive electronics, Raspberry Pi and steering assembly. The board drawings use physical pin numbers. The wiring tables below give the matching signals and software channels for the installed interfaces.

## Power rails

A steering correction can load the servo at the same instant the Pi needs to process a scan. The servo and fans use their own 8.4 V converter, which keeps their current off the 5.1 V regulator supplying the Pi and LiDAR. The motor bridge runs at battery voltage. All three branches draw from the battery packs through the main power switch and share board ground.

![Power flow from the two series-connected packs through the main switch to the motor, logic and steering branches](competition-power-flow.svg)

*Supply paths on the assembled car. The [voltage-check table](#wiring-checks-on-the-assembled-board) gives the corresponding contacts.*

The two LP-E6-format packs form a series pair through pad 3 on their battery connectors. Closing the main switch joins pack positive (`PW_SWTCH`) to the common input (`16VBAT`). On the regulated side, the Pi receives 5.1 V at header pins 2 and 4 and powers the camera through its ribbon cable. The schematic calls the logic rail `5VP` and the PCB calls it `P2(5V)`. The steering rail retains the board label `6VSRV` even though the specified converter setting is **8.4 V**.

| Original motor and sensor set | Peak power allowance |
| --- | ---: |
| Original 25GA-371 drive motor | ≈14 W |
| Steering servo | ≈11 W |
| Raspberry Pi 5 | ≈15 W |
| RPLIDAR S3 | ≈4 W |
| Sensors, I/O, camera and LEDs | ≈4 W |
| Total | ≈48 W |

The 48 W total is the sizing estimate for the original motor and sensor set, including conversion losses. About 22 W was the reported whole-car average during earlier driving. The Pololu motor and the depth modules change the load on the later car. The chapter describes how we used the earlier figures to select batteries and gives the converter load calculations. [Power distribution and sensor installation](../docs/hardware.md#power-distribution)

## Mainboard design

The Pi plugs into a GPIO bridge above the board, leaving the converters and motor driver individually accessible. The motor, battery contacts and switches occupy fixed positions on the PCB. Plugs around its edges carry power and signals to the LiDAR, steering servo and fans. The [hardware chapter](../docs/hardware.md#custom-main-board) shows the populated board and the battery carrier.

For assembly, the [M01 PCB layout](FE-WF-2025-M01-layout.png) locates each connector and the [M01 connector drawing](FE-WF-2025-M01-connectors.png) gives its contact order. Verify the converter setting at the contacts in the wiring table before attaching a load.

## Board design files

The EasyEDA project is named `Maincarl test`. Its outline and the motor, bridge, servo, LiDAR, IMU and fan pad assignments match the M01 drawings. The Gerber outline spans **122.809 × 91.567 mm** measured between the routing centre lines. The archive includes both outer and both inner copper layers, solder mask, silkscreen and drill files.

| File | Contents |
| --- | --- |
| [EasyEDA schematic](maincarl/schematic.easyeda.json) | Connector nets, power distribution and signal paths. |
| [EasyEDA PCB layout](maincarl/pcb.easyeda.json) | Board outline, footprints and copper geometry. |
| [Gerber archive](maincarl/gerbers.zip) | Fabrication layers and drill data from that export. |
| [Board parts list](maincarl/bom.csv) | Designators, quantities, footprints and supplier part numbers from the same EasyEDA export. |
| [Export record](maincarl/manifest.json) | Original filenames and SHA-256 checksums. |

The parts list covers 28 footprint positions in 16 groups. Each designator and footprint matches the published PCB layout. It lists the components represented in the board design. Use the [vehicle component list](../docs/components.md) for the Pi, converter and driver modules, sensors and harness materials. Check fitted parts against the bare board layout before ordering replacements.

The archive documents the board design. The fitted converter outputs and cable continuity require checks on the assembled unit. The schematic shows an `IOX` header with GPIO13 on contact 3, while this PCB export routes GPIO13 only to the 40-pin headers. Use the actual light harness and the software mapping below to identify that signal on the car.

## Board connections and software settings

The connector drawing labels physical Raspberry Pi header pins with `P`. Linux uses PWM channel indices or GPIO line offsets for these functions. For example, physical pins 38 and 40 are GPIO20 and GPIO21. Connector contacts in the following table are numbered on the board side, starting from the pin 1 mark in the [drawing](FE-WF-2025-M01-connectors.png).

| Board connector | Contacts in ascending order | Software or supply |
| --- | --- | --- |
| `SERVO` | 1 GPIO12 (P32), 2 `6VSRV`, 3 ground | `pwmchip0` channel 0 at 50 Hz |
| `BRIDGECONTROL` | 1 GPIO18 (P12), 2 GPIO19 (P35), 3–4 unconnected | Channels 2 and 3 at 20 kHz, used for reverse and forward respectively |
| `H2` | 1 ground, 2 unconnected, 3 battery supply after the main power switch (`16VBAT`), 4 unconnected, 5 `MOTOR1`, 6 unconnected, 7 `MOTOR2` | Drive bridge supply and motor outputs |
| `MOTOR` | 1 `MOTOR1`, 2 ground, 3 GPIO20 (P38), 4 GPIO21 (P40), 5 3.3 V, 6 `MOTOR2` | Quadrature A and B on `/dev/gpiochip4`, lines 20 and 21 |
| `SIG_SWTCH` | Switch contact 2 ground, contact 3 GPIO4 (P7) | `/dev/gpiochip4`, line 4, active low with pull-up |
| `LIDAR` | 1 unconnected, 2 ground, 3 Pi TX (P8, GPIO14), 4 Pi RX (P10, GPIO15), 5 `5VP` | UART to the ROS 2 driver, which publishes `/scan` |
| `IMU(IO)` | 1 unconnected, 2 3.3 V, 3 ground, 4 SCL (P5, GPIO3), 5 SDA (P3, GPIO2), 6 unconnected | I²C connection for the BNO085 |
| `FAN1`, `FAN2` | 1 `6VSRV`, 2 ground | Servo and fan converter branch |

Select plugs by both pitch and housing. The `MOTOR` footprint has six contacts at **2.00 mm** pitch. The five-contact `LIDAR` and two-contact fan footprints have **2.50 mm** pad spacing in the PCB layout. The `SERVO`, `BRIDGECONTROL`, `H2` and `IMU` headers use **2.54 mm** spacing. That spacing describes the board footprints. Check keying and pin 1 on the actual mating parts before building the harness.

The front light uses GPIO13 (P33) on `pwmchip0` channel 1 at 1 kHz. The rear light and board LEDs use GPIO11, GPIO5 and GPIO6. The camera uses the Pi camera ribbon, and the floor-facing OTOS uses I²C. The [Pi setup](../docs/setup.md#devices-and-services-on-the-prepared-pi) gives the device paths. [PWM configuration](../src/previous-version/src/prod/robot_core/hw_pwm.py#L6) · [DriveBase I/O](../src/previous-version/src/prod/robot_core/drivebase.py#L69) · [Raspberry Pi header reference](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#gpio)

## Wiring checks on the assembled board

Identify pin 1 from the board drawing and trace each lead from its board contact to the device before connecting the packs. Header positions in the table are given at the board. The LiDAR line names refer to the Pi, so Pi TX goes to the scanner's RX and Pi RX goes to its TX. The motor connector combines power outputs and low-voltage signals. Check that the device's two motor leads land on `MOTOR1` and `MOTOR2` and that its encoder power and signal leads land on the corresponding 3.3 V, ground, A and B contacts.

Use the connector drawing to identify the supply and ground at each check point. Check the converter outputs and their polarity with the corresponding loads disconnected. The Pi must be powered for its 3.3 V output to be present.

| Board check point | Positive contact | Ground contact | Expected supply |
| --- | --- | --- | --- |
| `H2` | 3 | 1 | Battery supply with the main power switch on, up to 16.8 V fully charged |
| `LIDAR` | 5 | 2 | 5.1 V logic converter |
| `SERVO` | 2 | 3 | 8.4 V steering converter, labelled `6VSRV` in the PCB |
| `IMU(IO)` | 2 | 3 | Pi 3.3 V output |

These are design pin assignments from the schematic and EasyEDA layout. Check the front light harness against GPIO13 at the Pi header before connecting it to the driver. For a supply measurement under load, keep the probe across the supply and ground at the load of interest. The converter setting and load-side voltage can differ because of wiring resistance and transients.

Once the supplies and harness are checked, use the [setup procedure](../docs/setup.md#running-the-original-motor-application) with the wheels lifted. Verify that the physical start switch changes the GPIO input, that the wheels turn in the expected direction and that the encoder sign agrees. The [chassis assembly](../docs/operations/chassis-assembly.md) gives the corresponding mechanical checks and calibration sequence.

## Drive and brake outputs

The drive bridge has two logic inputs. For forward drive the PWM writer clears channel 2 and applies duty to channel 3. Negative drive clears channel 3 and applies duty to channel 2. A full brake puts both inputs high, which pulls both motor terminals low through the bridge. At zero duty on both inputs the bridge output is high impedance and the motor coasts. The deadman branch asks the controller to release its brake toward zero duty. A coast request removes drive torque and leaves the stopping distance dependent on the vehicle's motion and resistance. [PWM output functions](../src/previous-version/src/prod/robot_core/hw_pwm.py#L404) · [Deadman handling](../src/previous-version/src/tests/perception_web_test.py#L5883) · [DRV8871 datasheet, bridge control](https://www.ti.com/lit/ds/symlink/drv8871.pdf#page=9)

In the [braking tests](../docs/testing/drivetrain.md#braking-tests), we measured travel from the brake decision to rest and recorded separately when full braking began. That let us see how much distance the initial pulse sequence used before the bridge applied continuous braking.
