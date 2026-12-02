# Challenge videos

| Open Challenge | Obstacle Challenge |
| --- | --- |
| [![Open Challenge robot on the field with its LiDAR map](open-challenge.jpg)](https://youtu.be/3aPxtPi-_KY) | [![Obstacle Challenge robot driving past traffic signs with its route map](obstacle-challenge.jpg)](https://youtu.be/hKOoEAfaaLw) |
| [Watch the Open Challenge on YouTube](https://youtu.be/3aPxtPi-_KY) | [Watch the Obstacle Challenge on YouTube](https://youtu.be/hKOoEAfaaLw) |

The Open walkthrough uses LiDAR wall observations to explain lane choice and the three-lap stop. The Obstacle walkthrough connects the sign measurements to the route through the gates and the reverse entry into the bay.

## Open film and wall evidence

The film opens with three clockwise laps around the 1.4 m island and a controlled stop in the starting section. Eight stationary LiDAR sweeps locate the rear axle before departure. The walkthrough uses the recorded returns to explain how the Open planner reads the wall layout and chooses a line. [Filmed run settings](../docs/testing/field-recipes/fdd7e.json) · [Open route strategy](../docs/driving-strategy.md#open-challenge-corridor)

| Time in the walkthrough | What to look for |
| --- | --- |
| 00:23 · Starting pose | Stationary sweeps locate the rear axle from the walls. In the automatic profile the classifier also uses the inner barrier to establish the mode and direction. |
| 00:42 · Starting wall | Returns along the inner wall beside the car show how far that face sits from the starting zone. |
| 00:52 · Near extension | Returns continue beyond the corner of the nominal one-metre-square barrier, showing that the next corridor is narrower. |
| 01:02 · Clear corridor | Rays reach the outer wall through the space an extension would occupy. This is evidence that the corridor on that side is clear. |
| 01:12 · Opposite extension | As the car advances, returns reveal the remaining wall face. The resulting layout gives the planner a width for each straight. |
| 01:27 · Lane choice | The outside line leaves room for the inner barrier in a narrow or unconfirmed section. The inside line shortens a confirmed wide section. |
| 01:38 · Race pace | Two lines per straight keep the number of straight segments and corner transitions small enough to tune on the car. |
| 01:47 · Finish | Field position gives the lap count. The final return ends with the full car at rest inside the starting section. |

[Recorded wall observations and lap gates](open-observations.json) · [Field runs and measured lane changes](../docs/testing/open-layout-matching.md#recorded-route-changes)

## Obstacle film and sensor evidence

The timed drive demonstrates onboard steering, braking and parallel parking on a configured six-sign course. From the first moving command, the car completes three laps and parks between the physical dividers in **37.48 s**. The walkthrough uses recorded LiDAR, camera and depth views to explain sign observations and passing sides. The latest Surprise Rule campaign checks automatic startup and live route decisions in both directions. Its Candidate 55 records reconstruct 42 correct-side crossings on two runs with the physical dividers in place. [Filmed parking timing](../docs/testing/international-integration.md#physical-signs-and-bay-dividers) · [Current live-sign field evidence](../docs/testing/field-evidence/#candidate-55-video-review)

| Time in the walkthrough | What to look for |
| --- | --- |
| 0:55–1:13 · Standing start | The walkthrough points out the walls and bay panels used by the startup classifier. The 105-run campaign shows physical-switch starts and onboard direction selection. [Startup validation](../docs/testing/german-final.md) |
| 1:26–1:48 · First sign | In the selected right-hand depth frame, the sign spans 18 rows at about 432 mm range, equivalent to about 90 mm of apparent height. The recorded colour frame shows green. |
| 2:13–3:08 · Planning and steering | The planner uses three gates per straight. Two possible sign positions and five axle targets at a gate let it select a passing side and switch lanes. Pure Pursuit steers towards a point ahead on the spline. [Gate and lane geometry](../docs/driving-strategy.md#gates-slots-and-lanes) |
| 3:08–4:56 · First-lap observation holds | The first pause follows departure and the next three are near corners. In the final example the horizontal scan passes over the short sign. The more distant red sign spans five rows in the depth frame, about 50 mm of apparent height. The standard red sign calls for a right pass. The 50 mm red sign calls for a left pass under the Surprise Rule. [Sign observations](obstacle-observations.json) |
| 4:56 onward · Reuse the route and park | The car reuses the route for two more laps. Floor odometry advances the pose between wall matches. After the third lap the car stops alongside the bay, reverses to staging and completes the reverse entry. [Parking sequence](../docs/testing/parallel-parking.md#parking-sequence-and-handoffs) |

`python video/check_obstacle.py` recalculates the apparent heights from the selected pixel spans and ranges. It also applies the packaged passing rule to the known heights. For live recognition, the [field campaign](../docs/testing/german-final.md) shows how the car finds signs with LiDAR and confirms their colour on board. A separate [desktop check](../docs/testing/obstacle-decision.md#checking-the-same-decision-in-the-release) feeds one of those recorded decisions to the packaged planner and compares its passing lane with the driven result.
