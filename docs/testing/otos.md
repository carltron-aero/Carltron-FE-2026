# OTOS testing

We use OTOS to get frequent motion updates between LiDAR scans. LiDAR then corrects the accumulated drift using the field walls. When we started driving faster, OTOS sometimes fell behind the motion measured by tracking. At first this looked like one problem, but we eventually found two. The program was sometimes reading the sensor too slowly, and the sensor could also miss movement even when we read it at the intended rate.

## Read rate

One detail that stood out was that some high-duty runs had fewer OTOS readings already during the early acceleration, before the robot was moving particularly fast. We tried stationary tests and duty sequences with the wheels lifted, then compared floor runs with encoder acquisition on and off. We measured the duration of the native I²C call separately from the time it took for Python to continue after that call returned.

![OTOS read rate and native-versus-Python delay in the floor A/B test](images/encoder-ab.png)

We drove four legs at 80% duty, with encoder acquisition on, off, off and on again. With it on, we got about 93 and 99 OTOS reads per second. With it off, both runs stayed near 150 Hz. The I²C calls themselves remained short, with a 95th percentile around 0.54–0.58 ms. Instead, the delay before Python continued rose to about 17 ms when the encoder was enabled. The program also used approximately one full CPU core in those stages, compared with about 15% with encoder acquisition off.

We recorded roughly 16,000 encoder events per second, including many repeated-polarity transitions. Together with the timing measurements, this points to the event-processing load delaying the OTOS reader. The comparison disabled GPIO acquisition, decoding, speed estimation and per-edge recording as a group.

Based on this, we left encoder acquisition off for the mounting sweeps. That brought the OTOS reader back to its requested rate without first changing the bus hardware. We could then investigate the missed movement separately.

## Tracking at higher speeds

In the faster straight runs, the OTOS speed sometimes flattened or dropped while Optical Motion Tracking still showed the robot accelerating. Even when the reported speed recovered, the missed distance could remain in its position. We therefore compared the reported velocity, changes in position and stationary start-to-finish displacement, rather than looking at the speed curve alone.

The sensor's optical-tracking warning helped identify some of these cases. In one later curve test, its position briefly moved backward while velocity still indicated forward motion and the status byte was 0x00. We compared position increments with reported velocity and recent fused motion to check whether the translation was usable. [Curve failure and saved-input replay](localisation-development.md#otos-tracking-errors)

## Checking motion near rest

At parking speeds, the size of the velocity reading matters when deciding whether the car has moved or settled. A parking trial with a 20 mm/s reverse request ended with `rest_not_confirmed`. We inspected the final one-second measurement window at the sensor interface to see why a speed-based check could remain active.

The 150 original transactions give identical X and Y position values. The median reported velocities were **−8.70 mm/s in X** and **−6.71 mm/s in Y**. Integrating the velocity registers over the 0.993 s sample span gives apparent movement of **−8.61 and −6.66 mm**, respectively. All nine diagnostic snapshots in the window reported status `0x00`. The discrepancy is present in the bytes returned by the module.

![Recorded X and Y position register changes compared with the travel implied by integrating both OTOS velocity registers](../figures/otos-stationary-registers.svg)

*The dashed line is the change in the native X and Y position values. The two solid lines integrate the corresponding native velocity values over the same timestamps. The axes here belong to the module's registered position, before the host's vehicle-frame processing.*

Camera 2 reported 16 distinct rear-axle positions under the nominal reference-time allowance, spanning **2.1 mm in field X** and **4.8 mm in field Y**. This gives a separate check on the scale of the observed motion, with frame timing and optical position variation still present. For the later parking launch comparison, we required displacement as well as successive speed readings before counting movement. [Native bytes and camera calculation](REPRODUCING.md#checking-otos-registers-near-rest) · [Parking launch criterion](parallel-parking.md#launching-the-parking-legs)

## Sensor orientation and replacement

We first tried rotating the sensor by 45°. The idea was to distribute straight-line movement across both sensor axes, instead of putting most of it on one axis. That could help if a per-axis limit was the main problem, but the test didn't give us a dependable improvement. The new mount also moved the window 1.9 mm forward and 39.9 mm left. It therefore observed a different strip of floor and had a different offset from the axle. Changing all three together prevents us from attributing the result to orientation alone.

Next we tried the spare OTOS. Its straight-line measurements looked more promising, although we also had to correct the mounting direction in the software and repair the loose wheel mounting. We repeated the sweep after those corrections. With several changes involved, we couldn't conclude that the first sensor itself was defective. For the following height comparison, we used the replacement after the repair and kept its recorded position, orientation and unit scale factors the same.

## Mounting height

SparkFun gives a 10–27 mm working range for glossy surfaces and notes that the suitable height depends on the floor. We measured from the sensor window and tested 10, 14 and 20 mm on our mat in the standard orientation, without encoder acquisition or onboard video. For each height, we planned two measurements per duty value from 55 to 100%. The 14 mm set combines several interrupted and continued runs, including three shortened 100% attempts. [SparkFun mounting guidance](https://docs.sparkfun.com/SparkFun_Optical_Tracking_Odometry_Sensor/hardware_assembly/)

![Height comparison using matched powered intervals and stationary endpoints](images/mounting-heights.png)

On the left, we compare how much distance OTOS recorded at different optically measured speeds. We stop these evaluation intervals at least 80 ms before the brake decision. Within each speed range we take one median per leg, then weight the legs equally. On the right, we compare the same 18 legs per height at 55–95% duty, leaving out the unequal shortened 100% attempts. Both plots use the unscaled readings. The data also includes the separate normalised analysis.

| Window height | Host read-rate range | Median / P95 absolute along-track endpoint difference, matched 18 legs | Legs with sustained severe motion loss, full analysed set |
| --- | --- | --- | --- |
| 10 mm | 149.0–151.0 Hz | 85 / 581 mm | 8 / 20 |
| 14 mm | 148.9–150.6 Hz | 53 / 244 mm | 2 / 21 |
| 20 mm | 149.5–150.8 Hz | 9 / 20 mm | 0 / 20 |

We recorded no I²C errors or writer faults in any of the three sets. To count a severe motion-loss episode, we required at least two adjacent overlapping intervals spanning 160 ms or more, with less than 80% of the optical movement captured after a low-speed gain correction. The condition had to hold for all three timing variants. This is our comparison rule, not a limit specified by the sensor manufacturer. At 10 mm, one episode occurred around an interval mean speed of 0.83 m/s. The failure therefore couldn't be explained by a single cutoff above 1.5 m/s.

![One 85% leg at each height, showing native speed and accumulated distance](images/mounting-traces.png)

These plots show the first 85% measurement at each height. The dotted line marks the brake decision, and the optical speed is calculated from the recorded positions. In the 14 mm measurement, the speed starts to recover after an earlier drop, but a distance error remains. We have included the stop in these plots so we can compare the final displacement as well. The powered-motion statistics above exclude that braking interval.

At 20 mm, the highest observed 150 ms speed window was near 2.10 m/s, with no episode meeting our powered-motion-loss rule. This was the best of the tested mounts, so we kept it for control development. We had only tested short straight legs, with different batteries and camera registrations between sessions. We also measured about 25 mm median lateral endpoint difference in the matched 20 mm legs. The 9 mm longitudinal result therefore doesn't describe the full position error, and the observed peak doesn't establish a reliable 2.10 m/s operating limit.
