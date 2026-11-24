# LiDAR response at a stationary wall

Beam-time compensation corrects for the motion of the scanner during one revolution. We still saw straight walls appear curved while the car was stopped during parking tests. That matters near a wall, where a biased group of returns can shift the fitted position perpendicular to it. We compared the native scanner returns with a straight-wall model before testing whether a learned correction would transfer to other parts of the field.

## Comparing return angles

We kept the native high-quality returns from a stopped parking recording, before ROS resampled them onto a uniform angle grid. Optical Motion Tracking supplied the scanner pose relative to the nominal lower wall. For each ray we calculated the range to that wall and projected the difference between measured and expected range onto the wall normal. A negative residual means the return lies closer to the car than the nominal wall.

At a scanner-to-wall gap of about **290 mm**, the median normal residual was **−2.7 mm** within 6° of head-on and **−69.7 mm** at signed incidence angles of +45° to +55°. After moving about 312 mm along the wall to a 297 mm gap, the median in the oblique band was **−65.9 mm**. At the closer 133 mm gap it was **−14.8 mm**. Within each of the four stops, the median difference between corresponding angle bins from alternating sweep sets was 0.3–0.8 mm. The effect was repeatable at each stop and present in native returns. The experiment leaves the effects of wall material, scan-plane alignment and the scanner's own response coupled.

![Wall-normal residuals from native stationary LiDAR returns at four scanner gaps](../figures/lidar-wall-response.svg)

*Each line and its dots use alternate sets of sweeps from the same stop. Shading marks the head-on and oblique bands used for the numerical comparisons. The gap is measured from the scanner, using the optical pose and the nominal wall.*

## Checking transfer to other locations

We fitted the apparent wall shape as a function of perpendicular gap, signed incidence and bearing relative to the scanner. We then compared that response with a straight-wall fit using the same published sweeps and the same deliberately perturbed starting poses. Both approaches estimated the robot's pose from LiDAR. The recorded optical pose provided the reference and the centre of the starting offsets.

The stationary published corpus had **902 sweeps at 66 stops in eight recordings**. For scoring we used one sweep per stop and four initial poses offset by 65–100 mm and 4–9°. The recording holdout excludes an entire recording from fitting the correction. The spatial holdout excludes groups of 420 mm field tiles. In both comparisons the same 263 of 264 trial pairs produced accepted positions.

| Held-out data | Straight-wall XY disagreement, P95 | Learned response, P95 |
| --- | ---: | ---: |
| Whole recordings | 26.2 mm | 13.9 mm |
| Groups of field tiles | 26.2 mm | 26.2 mm |

The lower error on new recordings depended on how the data were withheld. We kept the learned wall shape experimental. A narrower correction based on nearly head-on returns gave only a small change in the published spatial holdout below 150 mm, from 11.3 to 10.5 mm on 62 common accepted fits across eight stops. The native-data check covered two stops and changed P95 from 12.1 to 12.4 mm. This evidence supports accounting for viewing angle when diagnosing a bad fit. A reusable range correction still needs validation at known gaps and headings on other walls. [Profiles, paired results and calculation](REPRODUCING.md#checking-stationary-wall-response)
