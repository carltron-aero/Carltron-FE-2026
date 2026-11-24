# LiDAR motion compensation

The scanner builds each sweep over approximately 67 ms at 15 revolutions per second. At 1 m/s the car travels about 67 mm in that interval, and in a corner its heading changes as well. A beam measured near the beginning of the sweep therefore has a different origin and direction from one measured near the end. We compensate for that motion before using the walls to correct the vehicle pose. The [software architecture](../architecture.md#sensor-processing-and-control) explains where this correction enters the competition pipeline.

## Opposing-wall test

We used the geometry of the outer walls to test the motion correction separately from field localisation. A wall fit against the map can adjust the vehicle pose, which makes its residuals hard to interpret as a measure of scan distortion. We instead fitted a separate line to each of two opposing walls, leaving the angle and position of both lines free. Their measured separation and angular difference then reveal changes in the shape of the sweep.

We replayed six curve recordings. We assigned returns to the outer walls using the optical reference pose and the projection based on onboard motion, then held those assignments fixed across all three projections. The comparison contains 479 paired sweeps. The speed measured by Optical Motion Tracking was at least 1.4 m/s, the travel direction was within about 26° of the wall normal, and the fitted wall sections overlapped by at least 100 mm. We measured separation at the midpoint of that overlap against the nominal 3.0 m field width. Reversing the beam times tested whether the correction depended on the actual sequence of vehicle motion. [Selection and fit method](REPRODUCING.md#checking-moving-wall-pairs)

![Bin medians and fitted lines on two opposing walls for one recorded sweep, under the same three projection methods](../figures/lidar-wall-pair-example.svg)

*A sweep recorded at 1.73 m/s by Optical Motion Tracking, selected at the median reduction in absolute separation error. Points are medians of the retained wall returns in 100 mm bins. Each line is fitted independently within its observed wall segment. The horizontal line at zero marks the nominal wall.*

In this sweep, one pose for all beams put the walls 29.1 mm farther apart than nominal. Using onboard motion to project the beams put them 1.5 mm closer together than nominal. Reversing the beam times increased the apparent separation by 59.7 mm. The plots show where that change comes from. The two walls were observed at different stages of the same motion, so projecting every return from the midpoint gives one segment a different offset from the other.

![Cumulative distributions of absolute opposing-wall separation and parallelism error for a single pose, onboard deskew, and reversed beam times](../figures/lidar-wall-pair-errors.svg)

*Absolute separation and parallelism errors for the same 479 sweeps under all three projections. The dashed line marks the 95th percentile.*

| Projection | Absolute separation error, P95 | Absolute parallelism error, P95 |
| --- | ---: | ---: |
| One pose for the whole sweep | 45.4 mm | 5.36° |
| Beam-time correction using onboard motion | 13.0 mm | 1.84° |
| Reversed beam-time order | 90.7 mm | 9.27° |

Beam-time compensation reduced both errors. Reversing the beam times increased both above the one-pose result, consistent with a correction that must follow the actual sequence of vehicle motion. A common displacement of the two wall estimates can preserve their separation and relative angle, so these measurements establish improved geometry within a sweep. We evaluate field position separately in the [lap tests](localisation-development.md#lap-tests), using time-aligned Optical Motion Tracking.

We calculated the percentile by linear interpolation between ordered absolute errors. All three projections use the same 479 sweeps across six recordings and the same selected wall returns. Neighbouring sweeps share the turn and surface conditions. The independent unit for a repeat of this experiment is a recording.

The [stationary wall study](lidar-wall-response.md) examines the curvature that remains with the car stopped, using native scanner returns before ROS resampling.
