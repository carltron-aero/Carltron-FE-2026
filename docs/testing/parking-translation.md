# LiDAR translation during parking

The controller decides when to brake from the remaining distance to the lane-stop target. If the pose estimate falls behind the car, a correct braking command can still arrive too late. Increasing the influence of each LiDAR fit can close that gap, but a biased fit can also move the estimated pose abruptly just before a parking handoff. We used saved parking recordings to compare how different position-update policies respond to both conditions.

## Where the pose fell behind

During the v96 approach, Camera 2 observed **369 mm** of forward travel over a 0.56 s window. The reconstructed original LiDAR fits gave **359 mm**, the offline midpoint fits **357 mm**, and native OTOS position increments **326 mm**. Moving the OTOS comparison window by 25 ms in either direction changed its displacement by less than 1 mm. Of the 47 accepted LiDAR fits on that approach, **39 reached the 6 mm correction cap**. The control loop was receiving recent pose updates, with a median age of 6.2 ms, while the position estimate still lagged behind the camera. The car also exceeded the requested approach speed. [Lane-stop and brake trace](parallel-parking.md#a-missed-lane-stop)

## Comparing correction policies

We replayed the v95 and v96 recordings with the same accepted midpoint fits, release order and native OTOS observations. The reference camera was used for scoring. The 1,380 fit updates in the analysed intervals coincided with healthy OTOS translation. In the blended policies, the filter continues to use LiDAR heading while a separate field offset handles X and Y. That offset moves towards the new target over 55 ms. A new fit starts the next blend from the offset already applied.

We compared an uncapped filter update with four blended policies. One allows a correction of up to 5 mm per axis on any accepted scan. Two require agreement across two or three scans before correcting. The fourth permits up to 2 mm on a single scan, rising to 5 mm if one of the previous two fits supports that direction and offset. The agreement is evaluated separately for X and Y. In a second replay we biased four widely spaced fits per recording by 40 mm on one or both axes and measured the resulting departure from each policy's clean trace over the next 500 ms.

![Comparison of terminal disagreement and pose disturbance for five LiDAR translation policies](../figures/parking-translation-replay.svg)

*Each point on the left summarises one terminal window against Camera 2. The right panel shows how far the estimated pose moved from its clean trace after each injected fit bias.*

| Position-update policy | v96 terminal XY disagreement, P95 | Largest shift across eight injected fits |
| --- | ---: | ---: |
| Uncapped filter update | 13.9 mm | 36.7 mm |
| Blend with up to 5 mm per scan | 13.5 mm | 9.4 mm |
| Blend after two agreeing scans | 14.3 mm | 10.7 mm |
| Blend after all three scans agree | 67.8 mm | 11.2 mm |
| Blend from 2 mm up to 5 mm with agreement | 14.1 mm | 6.1 mm |

The three-scan rule delayed genuine correction on the v96 approach. Granting a small correction immediately kept disagreement close to the fixed blend while reducing the largest disturbance from a biased fit. This supported carrying the 2-to-5 mm per-axis rule into further testing. The v96 nominal comparison uses 16 common camera frames. Shifting the comparison by ±25 ms changes the two-of-three P95 from 14.1 mm to 9.5 or 27.9 mm, so small differences between the leading policies are difficult to resolve. Changing the policy in replay holds the observed vehicle motion and LiDAR inputs fixed. Steering, stopping position and clearance under the new policy require a driven comparison. [Residual samples and calculation](REPRODUCING.md#checking-the-parking-translation-replay)
