# From a pillar observation to a locked route

The camera can return a colour only for the sector we ask it to inspect. The route planner needs something more durable. It must know which physical pillar that reading describes and retain the decision when the car can no longer see it. We use a field-relative slot to tie the LiDAR cluster, subsequent colour queries and the passing decision together.

## Recorded red pillar

In a clockwise drive from our Obstacle validation campaign, the right-side slot first reported itself occupied at **2.13 s** on the race clock. Scan 24 contributed 13 points to the cluster for slot `right_60_0`, whose nominal field coordinates were X = 0.90 m and Y = −0.50 m. Its colour was still unset.

The first camera query used a cluster bearing of 240.09° and range of 0.976 m. Applying the 178.4° offset and wrapping at 360° put the sector at 58.49° on the image ring. Its width was 2.27°, which selected 79 pixels. Only 10 met the classifier's brightness and saturation conditions, below the minimum of 20 for that sector. The brightness check flagged 69 pixels. The frame timestamp was 57.7 ms earlier than the requested camera timestamp. The log establishes why the query failed the pixel-count check. It leaves the cause of the high brightness unresolved.

![Reconstructed camera crop with the first 58.49 degree ray, and an enlarged view of the 79 selected pixels in blue](../figures/june-camera-sector.svg)

*Pixel mask reconstructed from the first query. Blue pixels were passed to the classifier. The image intensities and the locations of valid pixels within the mask were unrecorded.*

Of the 26 queries, nine fell below the valid-pixel minimum. Eight met it but still returned `OTHER`. Seven of those eight had enough evidence to become a preliminary red candidate, then failed the stronger red test. For example, the 2.72 s query passed the pixel-count check with 27 of 79 pixels, and its calculated confidence exceeded 0.45. The red-strength check still rejected it. This second check uses hue support and red separation in RGB and Lab, so plausible colour in a few pixels is insufficient on its own. [Pixel filters and colour scores](../../src/previous-version/src/prod/robot_core/cammanager.py#L280)

At **3.34 s** the classifier first accepted red, with 18 of 26 valid pixels voting red. At 4.13 s all 55 valid pixels in the 83-pixel sector voted red. The slot acquired a persistent red label at **4.33 s**, about one second after the first accepted query. That update was logged as a stationary observation during the parking exit. The [journal calculation](REPRODUCING.md#reconstructing-the-camera-sector) reproduces the geometry and number of sampled pixels for all 26 queries. The colour votes come from the query log.

![Recorded camera queries, steering requests and the onboard rear axle trajectory past the red slot](../figures/obstacle-decision-june.svg)

*The upper-left plot shows individual camera classifications. The steering trace and field plot mark the first sampled update with the inside waypoint active and the later gate lock.*

## Gate choice and steering

To pass the red pillar on the right in this clockwise run, the planner put the waypoint on the inside of the course. It was already the active waypoint at **15.44 s** in the sampled approach, about 11 s after the slot acquired its colour. At **16.71 s** the planner marked the gate as passed and locked the inside choice for later laps. The lock record identifies the same red slot. The estimated rear axle position at lock was X = 0.734 m and Y = −0.462 m, on the inner side of the nominal pillar position. [Gate locking in the planner](../../src/previous-version/src/prod/robot_core/navigation_global.py#L2353)

On this approach Pure Pursuit was already tracking the inside route before the gate lock. At the lock update the controller's forward-speed estimate was 0.700 m/s. The Obstacle configuration increases lookahead linearly from 0.16 m at rest to 0.44 m at 1.0 m/s, giving **0.356 m** along the route at that update. The recorded steering request was **−2.48°**, and the speed setpoint was 0.72 m/s. The steering trace shows the request adjusting across the gate and increasing into the next turn. [Pure Pursuit geometry and steering conversion](../driving-strategy.md#following-the-route)

All 12 gates had locked by **17.71 s**. The car reused those decisions through the third lap and completed the run with a confirmed park.

## Checking the same decision in the release

Run the [desktop evidence check](../../REPRODUCE.md) to feed the recorded red colour and the position of slot `right_60_0` to the packaged planner. With clockwise travel it selects the inside lane, 0.80 m in from the outer wall, for the same gate as in the drive log. This check starts with a confirmed sign, so it isolates the lane decision. The field trace above shows how the car obtained the colour and reached that gate. [Packaged gate planner](../../src/competition/src/prod/robot_core/navigation_global.py#L2068)

## From steering request to servo PWM

At gate lock, the 0.356 m lookahead describes distance along the route. The selected target coordinates went unrecorded. The −2.48° request is downstream of navigation's steering limits, filter and output scale. From that point, the sequence numbers let us follow delivery of the command to the PWM writer. [Steering command calculation](../../src/previous-version/src/prod/robot_core/perception.py#L5416)

Before gate lock, the `−2.45°` request submitted at 16.689 s became `−0.06129` on the normalised scale of ±40°. DriveBase added `−0.017` of centre trim and queued `−0.07829` as sequence 180. At gate lock the incoming request changed by only `0.00076` on that scale, below the `0.004` threshold for a new write. The log shows sequence 180 applied by then. For that normalised target the 50 Hz PWM driver computes a **1,460.857 µs** pulse. At 16.748 s, a new request differed from the previous submission by `0.00405` and produced sequence 181. By the 16.787 s sample the writer had applied it. [Submission threshold](../../src/previous-version/src/tests/perception_web_test.py#L2600) · [Centre trim and queue](../../src/previous-version/src/prod/robot_core/drivebase.py#L1406) · [Pulse conversion](../../src/previous-version/src/prod/robot_core/hw_pwm.py#L375)

![Steering request including trim, queued target and applied PWM target around the gate lock](../figures/june-steering-delivery.svg)

*Drive log around gate lock. Steps connect successive log samples. The applied series is the PWM writer's recorded target. The trace has no independent measurement of servo angle or wheel angle.*

The telemetry extract preserves the measurement identifiers, slot transitions, gate record, 82 approach samples and 12 steering-delivery samples. Camera times refer to logged classifier results. The trace uses onboard rear axle estimates and requested steering angles. The manifest identifies the recording by timestamp. The implementation links point to the repository's archived validation build. In a separate [timing study](sign-timing.md), we matched 38 camera results to their logged confirmations and reconstructed when the LiDAR evidence for the same slot became available.

## Speed limit at the next corner

The same run lets us follow the locked route beyond the red pillar. The clockwise right-to-bottom corner takes a tight inside lane past the red pillar and leads out toward an outside lane to pass the green pillar on the next straight. The waypoint labels carry this lane transition as part of the planned path. Navigation checks the upcoming path samples within **0.32 m** and limits the speed to **0.72 m/s** when it sees a qualifying transition. At the start of both later-lap passages, the active waypoint was still the tight inside gate. The path already included the entry and blend of the corner ahead. [Transition search and ceiling](../../src/previous-version/src/prod/robot_core/navigation_global.py#L5453) · [Validation-build default settings](../../src/previous-version/src/prod/robot_core/perception.py#L18362)

All 12 gates were locked and the normal navigation ceiling was **1.10 m/s**. At the first corner-cap sample, the raw speed request fell to 0.72 m/s in both passages. The delivered request approached that value under the **1.40 m/s²** command deceleration limit. OTOS speed gives a separate estimate of how the car responded. [Command rate limit](../../src/previous-version/src/prod/robot_core/perception.py#L5550)

| Passage | Cap starts, race time | Request reaches 0.72 m/s after | Peak steering request after cap starts | OTOS speed, first to last active sample |
| --- | ---: | ---: | ---: | ---: |
| Lap 2 | 23.72 s | 0.26 s | +17.3° at 0.83 s | 0.94 to 0.74 m/s |
| Lap 3 | 30.85 s | 0.24 s | +21.8° at 0.72 s | 0.92 to 0.75 m/s |

![Onboard rear-axle paths, navigation ceilings, speed requests and steering requests at the same corner on laps two and three](../figures/june-corner-transition.svg)

*Solid lines show lap 2 and dashed lines show lap 3. Stronger path segments mark the active cap. The open circles mark its first logged sample. The grey outer lines show the nominal field corner. Dots on the steering traces mark each active window's largest request.*

The cap was active for about one second in each passage. In both cases the speed request had reached the lower ceiling before the steering request peaked. The two passages show how the route changes the speed request with the passing sides already locked. The plotted angles are requests. Position and speed come from onboard estimates. [Recorded samples and time alignment](REPRODUCING.md#checking-the-locked-lap-corner)
