# Open Challenge widths and localisation

The [width-adaptive Open planner](../driving-strategy.md#open-challenge-corridor) uses the measured corridor width to choose a lane. We also investigated whether the same movable inner walls could improve the LiDAR pose estimate. They can contribute nearby observations when their positions are known. Before that, a matcher that assumes a fixed inner rectangle can interpret a changed wall position as an error in the robot's pose.

The [Open film](../../video/#open-film-and-wall-evidence) shows where the wall evidence comes from and illustrates the two possible lines. The measured runs below follow the adaptive planner from those width observations to the lane changes on the course.

## Recorded route changes

To see how measured width affected the driven route, we compared two saved Open runs with identical launch arguments. The mixed-width run logged median gaps of 0.95–0.96 m on three straights and 0.57 m on the left. In the all-narrow run, all four medians lay between 0.57 and 0.58 m. The classifier compares each accepted gap with 0.80 m and uses a vote across observations. Both runs began with a bottom-straight estimate from startup. In the mixed layout the two side distances added to 0.960 m. In the all-narrow layout the same calculation gave 0.587 m. The startup estimate enters once with weight three.

In the mixed run the planner selected the inner lane on the bottom at **10.11 s**, before the first lap completed at **12.15 s**. That let the return corner lead into the inner lane. It then applied the top change at 13.99 s while the car was on the left, and the right change at 15.93 s while it was on the top. This stagger keeps the lane changes at corner entries between straights. The narrow left straight kept its outer route. The all-narrow run retained the outer route throughout.

![Onboard rear axle traces for the first and second laps in mixed-width and all-narrow layouts](../figures/june-open-routes.svg)

*First two laps of each run. Lines show the logged rear axle estimates in the field frame. The square shows the nominal outer boundary. The inner barriers were inferred from LiDAR, so the plot shows the route without drawing surveyed barrier positions.*

In the central 0.40 m of each straight, the estimated rear axle moved **0.30–0.40 m inward** from lap one to lap two on the three wide straights. Its median offset changed by about 0.03 m on the narrow left. In the all-narrow layout none of the four medians changed by more than about 0.02 m. Both runs finished three laps, in 28.54 s and 32.06 s respectively. [Run data and calculation](REPRODUCING.md#checking-the-open-route-changes)

## Recovering during an Open run

An Open route can still need a protective stop. Two further runs used identical launch arguments, with one driving clockwise and one counterclockwise. Both ultimately selected the inner lane on the bottom and right straights. We matched each field recording to its drive log using the recorded telemetry display. The initialisation time, each lap interval and the total agreed to the displayed hundredth of a second.

| Direction | What interrupted lap two | Lap two | Start to logged stationary finish |
| --- | --- | ---: | ---: |
| Counterclockwise | Near-field LiDAR brake, reverse and creep | 12.85 s | 33.71 s |
| Clockwise | Localisation hold, then settled release | 11.05 s | 31.80 s |

![Onboard forward speed during two Open Challenge interventions, with bands for braking, reverse, creep, and localisation hold](../figures/june-open-interventions.svg)

*The line is the onboard OTOS speed estimate. Shading marks the logged protection state or command. Times are measured from run start.*

In the counterclockwise run, the near-field guard requested braking at **17.68 s**. It reported 55 close returns, with the nearest reported forward coordinate at 0.27 m. The controller requested reverse at **19.76 s**. It then reported about 0.21 m of reverse progress against a 0.22 m target before resuming in creep at **21.51 s**. The return to the normal state was recorded at **22.39 s**. The controller completed the remaining laps and stopped. [Brake override](../../src/previous-version/src/prod/robot_core/perception.py#L5795) · [Reverse command](../../src/previous-version/src/prod/robot_core/perception.py#L3488)

In the clockwise run, the wall matcher lacked a current measurement. The localisation hold became active at **16.65 s**, and the first hold command appeared at **16.69 s**. The controller released it at **18.68 s** with the reason `settled` and a count of six. We use this case alongside the [two Obstacle timeouts](german-final.md#otos-contamination) to distinguish a hold that recovered wall measurements from cases that resumed when the timer expired. [Settled release](../../src/previous-version/src/prod/robot_core/perception.py#L1965) · [Timeout release](../../src/previous-version/src/prod/robot_core/perception.py#L1297) · [Clock match, logs and calculation](REPRODUCING.md#checking-the-open-recovery-records)

## Moving-scan simulation

We generated all 16 combinations of wide and narrow straights in both driving directions and perturbed the nominal widths by up to 90 mm. For each of the two scan profiles, we tested 72 known poses per layout and direction, for 2,304 simulated sweeps. Each sweep spans 66 ms. The simulated vehicle moves during acquisition, and the matcher compensates for that motion using a noisy motion estimate. The degraded profile adds stronger geometric distortion and noise, a simulated obstruction and missing returns. Each map policy receives the same sweeps and initial estimates within a profile.

We compared an outer-wall fit, a fit that includes a fixed nominal inner map, and an outer-wall fit augmented by observed inner faces. The last policy learns those faces from earlier outer-anchored scans. The current scan can use previously confirmed faces and then contribute observations for the next scan. That ordering prevents a scan from authorising an inner face and immediately using it to correct its own pose.

![Grouped bars showing failed or high-error simulated fixes and the 95th-percentile position error among accepted fixes](../figures/open-layout-matching.svg)

*Each profile contains 2,304 simulated sweeps. The left plot counts each rejected fit or accepted fix with more than 20 mm of position error. The right plot reports the 95th percentile over accepted fits only.*

In the degraded profile, the fixed inner map produced **382** rejected or high-error fixes. The outer-only and confirmed-inner policies each produced **8**. The fixed map rejected 230 sweeps and returned 152 further fixes with more than 20 mm of position error. Using confirmed inner faces reduced the accepted-fit 95th percentile from 6.8 to 6.3 mm compared with the outer-only fit. The larger effect came from leaving an unconfirmed inner wall out of the fit. Once it was known, the benefit was smaller.

The paired sweep data retain one row per simulated sweep. `N` and `W` identify the four nominal corridor widths in bottom, right, top and left order. Empty error cells indicate rejected fits. To reproduce a plotted count, add the blank cells and values above 20 mm for the corresponding profile and policy. The 95th percentile uses linear interpolation between adjacent sorted accepted errors. These comparisons isolate pose matching under simulated motion and wall geometry. Complete-run evidence for the width-adaptive strategy comes from the [physical Open tests](german-final.md#validation-runs).
