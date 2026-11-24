# Measurement data and analysis

The repository contains the numerical results used in [Testing and development](README.md) and the [engineering journal](../../README.md). The full videos and native sensor recordings remain in our separate development archive. Those recordings are needed to repeat marker detection and scan matching from raw observations.

The [field-measurement check](field-2225a/) uses Python alone to reproduce the 44.65 s parallel-parking result and the speed bands behind our 20 mm floor-sensor mount. The [mission-transfer study](../../models/simulink/parking-arc/mission-transfer/) includes the Simulink model and recorded endpoints for the nine-turn comparison.

## Recalculating journal results

For a short desktop check of the validation finishes and west-bay field records, start with [the reproduction guide](../../REPRODUCE.md).

From the repository root, run the following with Python 3.10 or later.

```bash
python tools/experiments/journal_results.py
```

The script verifies the [included journal exports](data/journal-manifest.json) by SHA-256 and uses only the Python standard library. It reports the original-motor drivetrain calibration, battery comparison, sustained circle speeds and duty, v67 steering comparison, paired LiDAR percentiles, Open simulation results, the recorded red-pillar decision, and the parallel-parking endpoints and launch delays. The wall and Open comparisons use linear interpolation for the 95th percentile. The Open comparison keeps rejected fits in the overall count while computing its error percentile from accepted fits.

For the driving archive total, the script sums the drive counts and distances in the [daily drive ledger](data/drivetrain-exposure.csv). The [drivetrain notes](drivetrain.md#recorded-driving-distance) describe how we assigned individual drives and estimated their distances from the saved recordings.

The [current-motor validation export](data/international-drivetrain-validation.json) records fixed-effort reverse trials, both charged-pack comparison summaries and the individual bay-test outcomes. To reproduce the [current motor chart](../figures/international-drive-calibration.svg), run `python tools/experiments/render_international_drive.py` with the figure requirements installed. It plots the recorded optical slopes and solves the archived forward model for duty at steady speed and at a requested acceleration of 1.0 m/s².

For the [red-pillar queries](data/obstacle-decision-june.json), the script checks the bearing, sector width and selected pixel count for every logged query. The [camera sector calculation](#reconstructing-the-camera-sector) gives the pixel geometry and figure command.

For the [parking endpoints](data/parallel-parking.json), it places the archived body outline at each settled optical pose and checks the four calculated margins against the recorded virtual bay margins. The lane-stop calculation combines the settled optical position with recorded travel after braking to infer the brake position. The launch calculation applies the distance and speed thresholds to the [v64 samples](data/parking-launch-v64.json) for all 18 parking legs.

These calculations start from the processed exports. The [steering model](../../models/#linkage-geometry) has a separate calculator based on the CAD pivot and anchor coordinates.

## Counting parallel parking results

For the standalone trials, open `parking_cohort` in the current-motor export. Count a driven approach-to-park cycle once it records a driving phase or an interruption during the attempt. A setup placement, stationary check, simulation or isolated calibration leg stays outside the count. Onboard or optical footprint containment determines the finish flag. A later failed return to the start leaves the parking outcome intact. The 119 scored or interrupted cycles include 112 contained finishes. [Per-cycle records](data/international-drivetrain-validation.json)

## Checking control timing

The [timing export](data/control-timing.json) holds start timestamps relative to the start of each 7.71 s matched stationary window. Subtract adjacent starts for each recorder and loop. To reproduce the original stationary P95, sort the samples and take the value at zero-based index `int(0.95 * n)`. Apply the same calculation to `drive_call_durations_ns` for the time inside the call. The last column counts intervals longer than 20 ms, which is 1.5 times the nominal 75 Hz period.

For the driven v96 approach, the export retains all 157 approach ticks, the requested duty at each tick and all 152 recorded `pwm2` completions before the final tick. Each write is assigned to the half-open interval from one control tick to the next. The recorded output uses the complemented duty, stored as `int((1 - duty) * 50000)` nanoseconds. We check the written value against that conversion and subtract the tick start from its completion. The v96 P95 uses linear interpolation between adjacent sorted values. The raw logs and derived comparison are identified by SHA-256 in the export.

```bash
python tools/experiments/journal_results.py
python tools/experiments/render_control_timing.py
```

## Original-motor duty sweep

The [segment export](data/june-duty-sweep-segments.csv) retains 53 forward segments from the original-motor duty calibration, including legs that timed out. Each row identifies its source recording, actual distance covered, nominal duty, scale factor, termination reason and retained speed sample count. The session archive separately excluded an interrupted recording. The leg target was 2 m. The plot uses the retained OTOS speed samples within each segment, including shorter legs at low duty.

![Original-motor full-charge and adjusted reduced-charge speed measurements for the previous motor](../figures/june-duty-speed-curve.svg)

*The previous 25GA-371 motor with the 21:60 gears. Markers are segment medians and whiskers show the 10th to 90th percentiles of retained samples.*

The original calibration normalised the reduced-charge readings by multiplying their speeds by `0.937667 / 0.8675`. The factor uses the two observed medians at 100% duty, so the agreement at 100% is a consequence of the normalisation. The separate overlap checks are at 75% and 85%. For the [49-point curve](data/june-duty-speed-curve.csv), the calibration took the median of the full-charge segment medians wherever a direct measurement was available. Elsewhere it took the median of the adjusted segment medians. `journal_results.py` checks all 49 values against that rule. The stored [original speed profile](../../src/previous-version/src/prod/robot_core/drivebase.py#L79) begins at 57% duty and uses the resulting values through full duty.

With Matplotlib installed from the [figure requirements](../../tools/experiments/requirements.txt), regenerate the figure from the repository root.

```bash
python tools/experiments/render_june_duty_curve.py
```

## Checking the integrated bay departures

The [event and camera extract](data/integrated-bay-departures.json) covers the two parked trials and the preceding interrupted departure. The origin of each event time is the first drive command with actuation enabled and a target above 0.10 m/s. Subtract the first navigation timestamp from the parking-state start to reproduce the navigation interval. The parked-state timestamp gives total elapsed time. The first and last commands held for bay alignment give the duration of that wait.

For each finish, take the median X and median Y of the ten Camera 2 samples between −0.15 and +0.85 s of the parked event. Compare that point with the rear-axle target at (1725.5, 115.0) mm. The extract retains the peak applied navigation duty and its sample count from the drive log, the original file hashes and the field observation about the manual nudge. The source of the [departure and navigation traces](../figures/integrated-bay-departures.png) is the same pair of recordings.

## Checking the late-sign and bay-start comparisons

The [comparison export](data/route-and-startup-checks.json) contains per-lap signed axle crossings, minimum distance to the sign, and the closest poses for the retreat and earlier-lane-entry variants. A negative crossing offset is the correct side for the counterclockwise green sign in this case. The body check uses the oriented outline and the square sign at the 10 ms vehicle step. A zero gap means the body and sign touch or overlap. The [closed-loop model and independent scorer](../../models/simulink/full-mission/#score-the-parts-a-finish-flag-misses) show how those quantities are calculated. The original, retreat-only and combined values come from successive runs of the Python vehicle model. The archived Simulink version runs the later controller.

For the bay check, keep the 66 windows with ten scans. Count a classification only when the solver returned a result. In the virtual-panel column, check direction, mode and that the solution is in the bay. The simulated geometry changes the return only if the ray meets a panel before the original return. The export also keeps the classifier state changes during both full replays without the original preloads, with time measured from the original first propulsion request. These exports can be checked offline without the native scan or camera archive. The original inputs and intermediate results are identified by hashes where included in the export.

```bash
python tools/experiments/journal_results.py
```

## Checking the v98 Open route

The [route export](data/v98-open-route.json) contains 547 planned rear-axle poses from the two closed loops generated by the v98 runner's fixed waypoints and path sampler. The planner's nominal sample step was 35 mm. Each pose gives field-centred X and Y in metres and heading in radians. The body polygon gives forward and left distances from the rear axle. Source hashes identify the candidate package, planner, parking geometry and body outline.

At each pose, rotate the body polygon by the planned heading and translate it to the rear axle. Test for intersection or containment first, assigning zero clearance in either case. For separate polygons, find the smallest distance from a body vertex to the island edge or from an island corner to a body edge. For the outer margin, use the minimum inward distance from any body vertex to the 3 m field boundary. The script reports both minima over the sampled poses and the figure draws the endpoints of the limiting body-to-island segment. The earlier axis-aligned enclosure method gives a 46.4 mm lower bound on the same sampled plan.

```bash
python tools/experiments/journal_results.py
python tools/experiments/render_open_route_clearance.py
```

The route calculation runs without the candidate controller. The separate saved-input integration check used the controller in the archived build and exercised the startup, translation warning and recovery. [Integration check and scope](international-integration.md)

The [physical parking rehearsal export](data/obstacle-physical-rehearsals-2026-11-24.json) gives the recorded parking states as intervals on the onboard clock, relative to the lane-stop command. Render the two timelines with `python tools/experiments/render_parking_handoffs.py`.

## Checking the battery comparison

The [v50 window export](data/battery-controller-windows.json) pairs stages by requested speed and repetition. It retains 464 controller samples from eight windows, each bounded by the recorded steady evaluation interval. The export includes the source attempt, window bounds, optical fit speed and hashes for the saved analysis and control trace. We use the second attempt for stage 2 of the original-pack block because the first stopped when the live tracking reference became stale. The two 1.10 m/s fresh-pack windows did not meet the 0.40 s minimum and remain outside the four steady comparisons.

Speed error is the optical fit speed minus the request. To check the limits, count samples where the magnitude of the integral term reaches 0.04 duty or applied duty reaches 0.75, using a duty tolerance of `1e-7`. Divide each count by its window's sample count. These are fractions of samples within the window. The results script reports the per-condition median absolute speed error and the range of integral-limit fractions. The [six-leg export](../../tools/experiments/data/target-speed.json) records the matching speed and mounting profile hashes and the shorter exploratory windows separately.

```bash
python tools/experiments/render_battery_response.py
```

## Checking the Open recovery records

The [two-run export](data/june-open-protection.json) records the run IDs and hashes for the original drive CSVs and manifests. Each run preserves the five times visible in the recorded telemetry panel and the corresponding values from the first `free_done` log row. The two runs use the same 58 launch arguments. They drove in opposite directions, so their elapsed times cannot isolate the effect of either intervention.

The 667 plot samples span 15.5 to 23.5 s after `race_run_start_t`. The curve uses `otos_forward_mps`. The highlighted intervals begin on the first row with the corresponding braking or reverse command, creep recovery state, or active localisation hold. The first row outside the interval provides its end. The guard fields preserve the trigger and its observed distances or settling result.

```bash
python tools/experiments/journal_results.py
python tools/experiments/render_june_open_interventions.py
```

## Checking OTOS registers near rest

The [register extract](data/otos-stationary-registers.json) keeps 150 original 18-byte reads beginning at register `0x20`, plus nine status snapshots from the selected second. It gives the campaign and trial IDs and SHA-256 hashes of the source chunks and tracking log. The trial used a 20 mm/s reverse request and ended with `rest_not_confirmed`.

Decode each burst as nine signed little-endian 16-bit words in the module's position, velocity and acceleration order. For the first two position words, use `10 / 32768` m per count, and for the first two velocity words, use `5 / 32768` m/s per count. Calculate position change from the first word pair. Separately integrate each velocity axis with the trapezoid rule over the recorded sample intervals. [SparkFun Python register map and conversions](https://github.com/sparkfun/Qwiic_OTOS_Py/blob/master/qwiic_otos.py)

The camera rows are deduplicated by registration, camera and source frame timestamp. They use the midpoint of the shortest saved clock-exchange bracket to map camera times onto robot time. With the existing 120 ms reference-time allowance, 16 poses fall in the one-second window. The results script also reports the field-coordinate spans at allowances of 0 and 240 ms. These settings check sensitivity to alignment on the same recorded interval. Camera field axes remain separate from the module register axes.

```bash
python tools/experiments/journal_results.py
python tools/experiments/render_otos_stationary.py
```

## Checking sustained speed

The [v100 export](data/circle-v100.json) joins the saved control samples, the processed Camera 2 speed series and the finishing-stop record for `curve-pilot-c374983252c0`. It preserves 760 control samples and 453 optical samples from the four measurement laps and the partial finishing lap. Times are relative to the start of the first measurement lap. The hashes identify the archived inputs. The optical series and time mapping are processed results.

Camera speed uses the distance along successive rear-axle observations divided by elapsed time. Each one-second window uses inferred frame cadence and a chord-to-arc correction from the change in heading between samples. Windows with a gap over 90 ms or less than 0.945 s of support have no speed value. The lap medians use only windows at least one second after the lap starts, matched to a steady-speed control sample by time. The four medians contain 68, 64, 65 and 63 overlapping windows respectively.

The duty median uses the recorded applied PWM during each lap. For time at near-full duty, we weight each steady control sample by the interval to the next control sample and count the intervals at or above 99.9% duty. Steady samples are within 0.015 m/s of the lap request and outside the entry, stopping and slow-home phases. The fifth lap remains in the figure as a partial finish. Run `journal_results.py` for the four completed-lap summaries and regenerate the figure with Matplotlib.

```bash
python tools/experiments/render_circle_speed.py
```

## Checking the two recovery traces

The [recovery export](data/june-recovery-traces.json) contains 922 and 1,389 consecutive drive-log rows for the two Obstacle validation timeouts. Each starts at the first row with `localization_hold_active=1` and ends at the last saved row. The data use the drive log's `t` with the first timestamp subtracted. The source hashes identify both drive logs and run manifests. The archived outcome table records the one-lap results independently of these extracts.

To measure hold duration, use the timestamp at the first row where the active flag clears. Take the maximum logged `localization_hold_settled_count` while the flag is active. For the delay to braking, subtract the timestamp of the first `cmd_reason=ok` after release from that of the first `collision_lidar_hard_brake`. The table counts contiguous groups of equal command reason. The collision trigger counter can advance several times during one brake episode, so it measures a different quantity. The duty trace uses the drive writer's logged applied output. The report supplies the physical inspection and overall time-limit outcomes.

Regenerate the plot from the repository root with Matplotlib installed.

```bash
python tools/experiments/render_june_recovery.py
```

## Checking steering prediction

The [v67 export](data/pursuit-feedback-lead.json) contains a sampled copy of the planned home-to-home loop, matched controller windows and the processed optical observations for `curve-pilot-fe2fa24d63a4`. The source hashes identify the archived files. The 12 straight windows cover the same three physical sides on each measured lap. They omit the launch and return sections and use the central 10–88% of each nominal straight based on recorded controller progress. The 299 command and gyro samples are from the same control ticks, at roughly 20 ms intervals. Time in the plot starts at the first included sample for each window.

The steering metric takes the RMS of successive differences in the logged normalised command. For yaw rate, fit a least-squares line against sample time separately for every straight window and take the RMS of the residual. Each lap reports the median of its three straight RMS values. Straight 4 is shown for the 1.6 m/s pair. Its reduction in command-step RMS is the middle of the three matched results at that speed.

The optical series retains 566 valid rear-axle positions on the four measurement laps. The archived review projects each position onto the route, using the preceding optical positions to track progress. We group the positions by the latest preceding controller tick on the recorded clock mapping. Steady speed uses camera-derived speed to summarise frames whose ramped speed request is within 0.015 m/s of the lap target and whose preceding tick has neither entry nor stopping active. The whole-lap cross-track P95 uses all retained frames in that lap and linear interpolation between ranks. [Optical reference and clock mapping](measurement-system.md#clock-synchronisation)

With Matplotlib installed, regenerate the figure from the repository root.

```bash
python tools/experiments/render_pursuit_feedback_lead.py
```

## Reconstructing the camera sector

The [recorded colour query export](data/obstacle-decision-june.json) records the LiDAR bearing and range, sector width, sampled and valid pixel counts, and the classifier output before the confidence check. We match these fields to the archived CSV by the exact measurement ID. The frame delta is the used camera timestamp minus the requested camera timestamp. The brightness count comes from the logged ratio of pixels flagged by the brightness check multiplied by the sector pixel count, rounded to an integer.

The script uses the recorded camera crop and ring centre at column 562, row 544. It includes pixels 500 to 504 px from the centre. On this ring, 0° points down and 90° points left. It adds 178.4° to the cluster bearing and wraps the result to one revolution. The width is `2.22 / max(range_m, 0.05)` degrees, limited to 1.2–10°. The minimum valid-pixel count is one quarter of the sampled area rounded up, limited to 4–25 pixels. The script reconstructs the mask coordinates and minimum count from geometry and reads the recorded valid-pixel counts and colour results from the query export. [Recorded query geometry](../../src/previous-version/src/prod/robot_core/perception.py#L12826) · [Ring mask and classification](../../src/previous-version/src/prod/robot_core/cammanager.py#L131)

With Matplotlib installed, regenerate the reconstruction from the repository root.

```bash
python tools/experiments/render_june_camera_sector.py
```

## Reconstructing steering delivery

The [saved gate record](data/obstacle-decision-june.json) includes 12 consecutive DriveBase snapshots between 16.65 s and 16.80 s. The command section checks the ±40° normalisation, write deadband, centre trim and association between each submitted sequence number and the driver's recorded applied target. The first snapshot establishes the previous applied value and the first queued value. The pulse calculation uses the validation-build servo driver's 1,500 µs midpoint and 500 µs half-span over the normalised range, with nanosecond truncation. It has no electrical pulse probe or independent wheel-angle measurement. [Servo output driver](../../src/previous-version/src/prod/robot_core/hw_pwm.py#L375)

With Matplotlib installed, regenerate the steering plot from the repository root.

```bash
python tools/experiments/render_june_steering.py
```

## Recalculating planner coverage

The [planner export](data/june-planner-coverage.json) retains the layout key, direction and start variant, challenge mode and recorded result for each of 104 entries marked as a pass or issue. It records the hash of the original snapshot, the coverage settings and the generated class identifiers. The other 196 entries in that snapshot were Open variants marked as skipped. They contribute no coverage.

Download [engine.js from the pinned planner revision](https://raw.githubusercontent.com/carltron-aero/fe-test-suite/f161d6ba47c56195a9bf4148fd1333d6c98834dc/engine.js). The Node.js script checks its SHA-256, reconstructs the legal variants and compares the calculated target classes with the export. The graph shows classes that appeared in a passing record. The verification also reports classes associated with issues. It counts the planner records directly. The telemetry's lap and parking fields supply the separate complete-run results.

```bash
node tools/experiments/check_planner_coverage.cjs /path/to/engine.js
python tools/experiments/render_planner_coverage.py
```

The worked layout uses the `GI3-GI1-RO1-RO2` records from that export. Parse the key and compare `runVariantCoverage` for `CW:parking` and `CCW:parking` in the archived engine. Both include `P:N-N:GI1|RO1`. The two zone-start variants add different `Z:` entries. The plan view uses the sign centres defined by the [archived field drawing](https://github.com/carltron-aero/fe-test-suite/blob/f161d6ba47c56195a9bf4148fd1333d6c98834dc/app.js#L634-L659).

## Obstacle validation campaign

The [run export](data/june-obstacle-runs.csv) lists 470 Obstacle drives with recordings longer than five seconds. Each row identifies its phase. Development supplies 202 runs, integration 163 and validation 105. The original timestamped identifiers are preserved so the phase and result can be traced to the source record.

The export uses the final `race_full_gate_pass_count` in `drive_debug.csv` to count laps. A recorded parking confirmation or a final `smart_parking_state` of `parked` supplies the finish. For each phase, count the rows with at least three laps and `parking_confirmed` equal to `1`. The validation total includes both one-lap timeouts. The plot uses the recorded times in `ranking_time_s` up to 120 s. Each median line uses the points shown.

With Matplotlib installed from [the figure requirements](../../tools/experiments/requirements.txt), regenerate the chart from the repository root.

```bash
python tools/experiments/render_june_validation.py
```

### Matching the validation settings

We matched each of the 105 Obstacle validation rows to its `run_manifest.json` by run ID. The [configuration export](data/june-validation-configurations.json) preserves each manifest's SHA-256 and exact arguments. It identifies the [campaign argument parser](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L18120) by revision and file hash. We applied that parser's defaults to the recorded arguments, grouped identical settings and counted the finishes in each group. The source revision identifies the parser used for this calculation. The individual run manifests record the arguments themselves.

For the [recorded pillar run](obstacle-decision.md), the argument list is `A11` and resolves to `P3`. It sets `--lidar-axis-correction-max-error-m` twice. The parser uses the last value, `0.18`. The saved runs and their outcomes can be checked with `journal_results.py`. See [checking a recorded launch configuration](../setup.md#checking-a-recorded-launch-configuration) to use the same arguments in a sensor-only startup.

#### Comparing launch defaults across builds

The same launch command can behave differently after a source change because the run manifest records the supplied arguments. To isolate that effect, we evaluated the validation-campaign parser and the parser from a later development snapshot with the same 13 saved argument lists. We ran only the argument parser and disabled creation of log files. We verified both parser versions against their saved source hashes.

With no arguments, the parsers agree on 828 of 838 resolved settings. Eight settings still differ in every one of the 105 saved runs when the same arguments are applied to each parser.

| Setting | Validation campaign parser | Later development parser |
| --- | ---: | ---: |
| Competition start delay | 1.2 s | 0.6 s |
| First-lap cruise speed | 0.75 m/s | 0.89 m/s |
| Caution speed | 0.38 m/s | 0.48 m/s |
| Selected corner-transition speed limit | 0.72 m/s | 0.89 m/s |
| Party Mode colour window | 5 events | 10 events |
| Party Mode maximum colour measurement age | 150 ms | 600 ms |
| Parking exit speed | 0.18 m/s | 0.22 m/s |
| Heading change before leaving parking mode | 57° | 48° |

The other two differences are the forward and reverse parking-exit duty limits. Both defaults rose from 0.58 to 0.60. Every campaign argument list explicitly sets both to 0.58, so those two settings resolve identically. The pillar-run arguments also retain the 0.18 m LiDAR correction limit under both parsers. Party Mode stays off when those arguments are passed directly. The later automatic wrapper passed `--navigation-party-mode`, which activates its separate colour criteria. Use the recorded arguments with the [matching application revision](../setup.md#source-and-build-reference) when examining an earlier run. The resolver comparison describes configuration differences. The plots and run outcomes remain tied to the original recordings.

## Checking the locked-lap corner

The [corner export](data/june-corner-transition.json) uses the same `2026-06-14_17-52-09` Obstacle run as the recorded pillar passage, with launch argument list A11. It retains every sampled row in the stated window around each of the two later activations. The drive log and launch manifest are identified by SHA-256. The original one-based CSV line number includes the header. The waypoint labels are the future route targets recorded at the first and last active samples.

We select successive rows with `nav_speed_reason=full_gate_lock_corner_transition` and confirm that they have 12 locked gates and a 0.72 m/s navigation ceiling. Race time is the drive-log time minus `race_run_start_t`. Each plot uses its first selected sample as local time zero. The interval ends at the first following inactive sample. To report when the delivered request reaches the ceiling, take the first active row whose `cmd_target_speed_mps` is at most 0.72 m/s. Steering is `cmd_steering_deg` and speed feedback is `otos_forward_mps`. The visual connects log samples and leaves their original times intact.

```bash
python tools/experiments/journal_results.py
python tools/experiments/render_corner_transition.py
```

## Checking the Open route changes

The [two Open configuration records](data/june-open-configurations.json) preserve the common launch arguments, source hashes, startup gap estimates, final vote counts and first log entry for each switch to the inner lane. The route changes are identified from the `free_race_inner_*_applied_lane` columns, separate from the proposed lane. The first entry records when a change becomes visible in the log. The timing and finish fields come from `race_ranking_time_s`, `race_full_gate_pass_count` and `race_phase`.

The [trajectory export](data/june-open-trajectories.csv) includes 2,132 logged pose samples from the first two laps. It uses `otos_display_x_m` and `otos_display_y_m` in the field frame. For each straight, `journal_results.py` selects samples where the along-wall coordinate is within 0.20 m of the straight's centre. It subtracts the absolute perpendicular coordinate from the nominal outer wall position of 1.50 m, then reports the median offset for each lap. This makes the lateral route change visible while excluding the bends. The reported offsets measure the onboard trajectory relative to the field model. Actual wall clearance depends on pose error and vehicle width.

With Matplotlib installed, regenerate the trajectory figure from the repository root.

```bash
python tools/experiments/render_june_open_routes.py
```

## Checking the final reverse arc

The [reverse arc study](../../models/simulink/parking-arc/) supplies the Simulink model, frozen v38 and v39 calibration, optical endpoints and an independent Python verifier. It compares endpoint forecasts for the same recorded motion, then compares the steering policies using physically driven pairs. The motion before the final pose comes from the geometric model in the figure. The plotted measured points come from the settled Camera 2 observations.

## Checking clockwise parking and staging

The [v90 export](data/parking-staging-v90.json) identifies the campaign and preserves its hashes, the settings and outcomes of all 12 cycles, and the Optical Motion Tracking estimates that qualified at rest. The four plotted trials share the 80 cm lane, rolling handoff, 0.15 m/s reverse-entry setting and 60 mm terminal zone. The staging traces use `directed_speed_mps` from `rolling_staging` samples whose speed feedback source was OTOS. The horizontal coordinate is the controller's remaining staging distance.

The elapsed interval is the difference between the onboard pose timestamps recorded at lane stop and the staging endpoint. For rolling trials the latter is the `rolling_staging_stop` pose. The interval includes the entry turn and any time waiting for motion. It measures the whole handoff, with no isolation of motor speed from other timing variation. `journal_results.py` also transforms the [body outline](data/parallel-parking.json) to each usable Camera 2 pose and reproduces the clockwise axle errors and bay margins.

With Matplotlib installed, regenerate the staging graph from the repository root.

```bash
python tools/experiments/render_parking_staging.py
```

## Checking settled clearance

The [parked-pose export](data/parking-settled-clearance.json) preserves all 16 parked outcomes in the v90 and v95 campaigns, including one without a usable optical pose. It includes each rear-axle pose, the field-coordinate limits, the body vertices relative to the axle, and the archived optical clearance values. The source hashes identify the matching controller, outline, optical summary and calibration for each run.

Rotate the same outline by each pose's heading and translate it to its axle position. The left and outer-wall margins are the minimum outline coordinates minus the corresponding bay limits. The right and mouth margins are the corresponding upper limits minus the maximum outline coordinates. Subtract the optical margin from the onboard margin edge by edge. With the heading held fixed, an axle translation of `(dx, dy)` changes the margins by `(dx, -dx, dy, -dy)` in left, right, wall and mouth order. The remainder of the measured difference comes from changing the projection heading. This calculation isolates how the two pose estimates affect the footprint. The optical result uses a registered camera pose and the same virtual limits.

The scorer verifies all optical projections against the archived results. It tests the 10 mm screen by counting a finish if any of its four differences exceeds that allowance. The transfer check takes the maximum positive difference in one campaign and uses it as the other campaign's allowance. With Matplotlib installed, run both commands from the repository root.

```bash
python tools/experiments/journal_results.py
python tools/experiments/render_parked_clearance.py
```

## Checking the parking translation replay

The [parking translation export](data/parking-translation-replay.json) identifies both native recordings, the prepared optical replays and the SHA-256 values of the source comparisons. It contains the estimator-minus-camera X and Y residuals in millimetres for each common Camera 2 frame in the last 0.65 s before the recorded lane stop. We score the nominal alignment and both ±25 ms shifts. Each score uses the latest causal replay state, propagated at its velocity for at most 75 ms, with a frame retained only if all comparisons have a valid estimate.

The file also stores signed XY differences between the clean and biased replay of each policy. The samples span 0–500 ms after each biased scan became available at 5 ms spacing. The report uses the 95th percentile of planar camera disagreement for each terminal window and the maximum planar difference from the clean replay for each fault window. These calculations start with processed residuals. The raw capture and scan fitting remain separate from the calculation below.

```bash
python tools/experiments/journal_results.py
python tools/experiments/render_parking_translation.py
```

## Checking moving wall pairs

The [paired-sweep CSV](data/lidar-wall-pairs.csv) gives six recording IDs, sweep midpoint times on the robot clock, the axis perpendicular to the measured walls, and the signed separation and parallelism errors for the three projections. `optical_speed_mps` is estimated from the optical positions bracketing roughly a quarter second around the sweep midpoint. The column describes the selection speed. The deskew motion itself is derived from recorded onboard data.

In the replay, the optical midpoint pose and the normal projection with onboard motion select the outer-wall returns. The resulting wall and 100 mm bin memberships stay fixed for all three projections. We take a position median for each bin with at least two returns, and fit a separate robust line to each wall. Each fit needs at least five such bins and at least 420 mm of span. We use the portion where the along-wall support overlaps and multiply the difference between the two fitted coordinates at the overlap midpoint by the cosine of the mean fitted angle. Subtract 3.0 m for signed separation error. Subtract the lower-wall angle from the upper-wall angle for signed parallelism error. The results script reports the 95th percentile of the absolute errors across the same 479 sweeps, with linear interpolation between sorted samples.

The [recorded example](data/lidar-wall-pair-example.json) is the sweep at the median paired decrease in absolute separation error from one pose to beam-time correction. Its data include the plotted bin medians, each fit's slope and intercept, and the support intervals. The lines use the field coordinate at the optical pose as the intercept reference. This figure reproduces the extracted geometry, while the CSV supports recalculating the aggregate scores.

```bash
python tools/experiments/journal_results.py
python tools/experiments/render_lidar_wall_pair.py
```

## Checking stationary wall response

The [wall response export](data/lidar-wall-response.json) contains signed wall-normal residuals from the head-on and oblique bands at four stops, the two alternating-sweep bin series, and paired fit errors. The residual is the range error multiplied by the cosine of incidence. The bins are 4° wide and each median uses at least four eligible returns. The geometry uses the optical pose, scanner offset and nominal lower wall. The source corpus subsamples the finite native ranges to 420 entries distributed in sweep order before selecting wall returns. The export gives its SHA-256 and those of the four holdout reports.

The two broad holdout comparisons use the first four perturbations from the same fixed sequence on each of the same 66 held-out stops. The scorer joins the two policies within each holdout by stop and seed and uses common accepted pairs for the position percentiles. It excludes unaccepted pairs from the percentile while retaining them in the attempt count. The near-wall checks select scanner gaps below 150 mm from their respective reports. A stop can supply several initialisation trials. The fit errors measure disagreement with the optical position used for scoring.

```bash
python tools/experiments/journal_results.py
python tools/experiments/render_lidar_wall_response.py
```

## Generating the archived figures

The [figure data](../../tools/experiments/data/) provide the values for nine additional figures.

From the repository root, with Python 3.10 or later, create an isolated environment:

```bash
python -m venv .venv-plots
```

Activate it with `source .venv-plots/bin/activate` on Linux/macOS, or `.\.venv-plots\Scripts\Activate.ps1` in Windows PowerShell. Then run:

```bash
python -m pip install -r tools/experiments/requirements.txt
python tools/experiments/render_figures.py --verify-only
python tools/experiments/render_figures.py
```

The script checks the data files against [`manifest.json`](../../tools/experiments/data/manifest.json) before plotting and runs entirely offline. By default, it replaces the nine generated PNG figures in `docs/testing/images`. Use `--output PATH` to save them elsewhere. Different font or library versions can change the PNG files even when the plotted data is the same.

## Test runs

| Data | Runs and evaluation |
| --- | --- |
| [Original motor floor sweep](../../tools/experiments/data/original-motor-floor.json) | 51 forward duty observations, including 50 accepted plateaus. Fixed window: start + max(0.7 s, 40% of active duration) to last active sample −0.35 s. Robust joint XY optical fit, at least eight frames over 0.3 s. No fastest-window search or battery correction. |
| [Raised motors](../../tools/experiments/data/raised-motors.json) | Original motor `motor-functional-20261024-004655` and installed Pololu `motor-functional-20261024-024102`. Forward and reverse late-window results, with quadrature validity. These are unloaded gearbox-speed conversions. |
| [First ground breakaway](../../tools/experiments/data/initial-breakaway.json) | `breakaway-03443b8eb4b4`: 11 ascending 50–60% trials. Four no-motion timeouts remain in the result. |
| [Start/hold comparison](../../tools/experiments/data/breakaway.json) | `breakaway-607dd218c9f2`: 22 paired trials at 53–54%. `breakaway-1bfa4a86528d`: 11 lower-duty hold trials at 45–49%. Optical speed fits use fixed target-phase windows, not initial drive or brake samples. |
| [Drive/coast and drive/brake](../../tools/experiments/data/drive-coast-brake.json) | `pwm-compare-03c0875e94b6`: ten legs, one per mode at 18, 15, 10, 8 and 5 cm/s. Three sensor summaries per leg. Target band is ±max(1 cm/s, 10% of target). Adjacent samples are not independent trials. |
| [Braking](../../tools/experiments/data/braking.json) | `brake-comparison-6ed697cf4d7c`: seven trials grouped by 70/75% duty and full/pulsed profile. Group values are medians. The 75% pulsed group has only one trial. |
| [Target speed and battery](../../tools/experiments/data/target-speed.json) | Fresh-battery `target-speed-023e07ee1b45` paired with the previous battery's test using identical speed and mount profiles. Six legs with four primary windows. The two unsupported windows are not filled with post-hoc substitutes. |
| [Encoder on/off](../../tools/experiments/data/encoder-ab.json) | `encoder-ab-59ecc9a060a3`: four floor legs at 80%, ordered on/off/off/on. The last leg stopped at a tracking boundary check. All four returned. These data come from the floor drives, excluding the earlier rehearsal without actuation. |
| [Rotated original sensor](../../tools/experiments/data/rotated-mount.json) | `mounting-sweep-5535ed47de85`: interrupted 45° campaign, with the changed lever arm recorded. Orientation, position and floor track changed together. |
| [Window heights](../../tools/experiments/data/mounting-heights.json) | Replacement sensor after wheel repair: 14 mm composite, 10 mm `mounting-sweep-d3f186b73d6f`, 20 mm `mounting-sweep-cd40e88c646d`. Full analysed sets have 21/20/20 attempts. The matched comparison uses 18 per height at 55–95%. |
| [Camera modes](../../tools/experiments/data/camera-modes.json) | Separate stationary binned/full samples at the same nominal position. The samples weren't taken simultaneously and only compare image detail. |
| [Learned camera position](../../tools/experiments/data/camera-learning.json) | Same 162 held-out straight images across three validation-selected learned variants. Geometric observations accept 47. The export retains missing counts, axis errors and the all-eligible denominator. |
| [Curve pilots](../../tools/experiments/data/curve-pilots.json) | `curve-pilot-f02b4f1b3a7a`: four completed 1.0–1.3 m/s requested laps. `curve-pilot-c05282da0704`: three completed 1.1–1.3 m/s laps, partial 1.4 m/s stage. |
| [Fusion development](../../tools/experiments/data/fusion-development.json), [recovery replay](../../tools/experiments/data/recovery-replay.json), [stop diagnosis](../../tools/experiments/data/curve-stop.json) | Exploratory model comparison, replay of already inspected recordings and reconstructed stopping branches. None is an additional physical drive. |

The manifest lists SHA-256 hashes for the source reports and included data files, so the analysis versions used here can be identified. It doesn't include the raw recordings. The competition source and first-run tracking tools remain in their own directories.

## Coordinates and timing

We compare positions at the rear axle midpoint. The optical calculation applies the marker's offset in the measured heading direction and an approximate height correction. Field X/Y are in metres, with headings and sensor transforms given in the relevant profile. Along-track displacement is projected onto the initial direction of a straight leg, so it measures only one component of the planar difference.

In the height comparison, the sensor is 157.7 mm forward and 16.1 mm right of the axle midpoint. Its configured orientation is 0.9°, with unit linear and angular scale. We measure height from the sensor window to the floor. The mounting dimensions come from mechanical and CAD measurements, without a survey of the optical centres.

For the mounting analysis, we kept the empirically estimated optical delay at 120 ms and varied it by ±20 ms to check timing sensitivity. The start/hold study used a separate 60 ms estimate from its return legs. These estimates belong to different recording sessions. Clock exchanges don't measure the exposure and buffering delays. We also kept the original optical mapping and timing for the curve results, without refitting the spatial map to improve agreement with the robot.

To compare missed motion during powered driving, we use intervals ending at least 80 ms before the brake decision. A severe episode requires two or more adjacent overlapping windows spanning at least 160 ms, with less than 80% captured displacement after low-speed normalisation, under all three timing variants. The low-speed gain is the median of the first 55 and 60% stationary endpoint ratios. We only use this correction for that diagnostic, leaving the raw sensor and unscaled figure unchanged. Speed-bin summaries weight legs equally because overlapping windows aren't independent drives.

## Interpreting the results

The median and 95th percentile describe the recorded observations, rather than a guaranteed error bound for future runs. We identify failed and shortened attempts separately. Their stationary endpoints can still be useful for comparing displacement, even when the driving test stopped early. A recording that closed correctly isn't automatically a successful drive.

Our Optical Motion Tracking reference has both spatial and timing uncertainty. We fit its spatial mapping from fixed markers, while the initial position and motion-based timing estimates affect the independence of the comparisons as described on the topic pages. These tests don't establish whole-field dynamic millimetre accuracy, one universal sensor failure speed or high-speed competition reliability.

## Printing the engineering journal

The [continuous journal](../../README.md#journal-contents) and [print edition](../Carltron-Engineering-Journal-2026.pdf) contain the same numbered chapters, figures and annotated code appendix. The build assembles the chapters in [contents order](../../tools/journal/chapters.json) and resolves cross-references to their sections in the combined document. The PDF adds a paginated contents table and bookmarks. Drawings, editable models and experimental data retain their repository links.

To rebuild it on Windows with Microsoft Edge installed, run the following from the repository root using Node.js 20 or later.

```sh
npm install --prefix tools/journal
node tools/journal/build.cjs --edge
```

On Linux, run `npx playwright install chromium` from `tools/journal` after installing the dependencies, then `npm run build` there. From the repository root, `node tools/journal/build.cjs --check` verifies the PDF against its sources without launching a browser.

## Supporting test records

| Measurement | How to read the export |
| --- | --- |
| [Open course simulated sweeps](data/open-layout-matching.csv) | Each row holds one simulated sweep. Empty error values indicate rejected fits. Use the [map-policy comparison](open-layout-matching.md) for the filter conditions and the [study manifest](data/open-layout-matching.json) for provenance. |
| [Simulink sign recheck](../../tools/experiments/sign-timing/recheck-comparison.json) | Compare the original and conditional-recheck outcomes for the same approaches. The [timing study](sign-timing.md#simulink-comparison) distinguishes the model outcomes from confirmations measured on the vehicle. |

## Route decisions in the published application

| Driving decision | Source |
| --- | --- |
| Open Challenge corridor | [Side probes and validity checks](../../src/previous-version/src/prod/robot_core/perception.py#L10983) · [Width consensus](../../src/previous-version/src/prod/robot_core/perception.py#L575) · [Startup vote weighting](../../src/previous-version/src/prod/robot_core/perception.py#L6505) · [Lane selection and application](../../src/previous-version/src/prod/robot_core/navigation_global.py#L365) · [Finish trigger](../../src/previous-version/src/prod/robot_core/navigation_global.py#L695) |
| Finding and confirming pillars | [Confirmation logic](../../src/previous-version/src/prod/robot_core/navigation_global.py#L1013) · [Camera classifier](../../src/previous-version/src/prod/robot_core/cammanager.py) |
| Building a route | [Release gate and lane selection](../../src/competition/src/prod/robot_core/navigation_global.py#L1993-L2148) · [Release gate and corner waypoint construction](../../src/competition/src/prod/robot_core/navigation_global.py#L2923-L3002) |
| Following the route | [Target selection](../../src/previous-version/src/prod/robot_core/navigation_global.py#L4990) · [Curvature calculation](../../src/previous-version/src/prod/robot_core/navigation_global.py#L5188) · [Speed-dependent lookahead](../../src/previous-version/src/prod/robot_core/navigation_global.py#L5030) · [Configuration defaults](../../src/previous-version/src/prod/robot_core/perception.py#L18224) |
| Speed, recovery and parking | [Corner transition speed logic](../../src/previous-version/src/prod/robot_core/navigation_global.py#L5453) |
| Corner geometry | [Release waypoint and heading settings](../../src/competition/src/prod/robot_core/corner_waypoints.json) · [Editor source](../../src/previous-version/src/tests/corner_waypoint_editor.py) |

### Editing a corner transition

The editor is a standalone browser tool. It needs no robot, GPIO or camera connection. Run it from the repository root with a copy of the release configuration. The following example uses a temporary directory on Linux.

```bash
scratch=$(mktemp -d)
cp src/competition/src/prod/robot_core/corner_waypoints.json "$scratch/corner_waypoints.json"
python3 src/previous-version/src/tests/corner_waypoint_editor.py --host 127.0.0.1 --config "$scratch/corner_waypoints.json"
```

Open `http://127.0.0.1:8090/`, select **normal corners**, **counter**, and **outer_pass → inner_pass**. Drag a handle or edit its coordinates and relative heading. **Save JSON** writes the scratch file. **Mirror Current** transfers this transition into the other direction by mirroring the local geometry. **Reload** reopens the last saved configuration. The position axes run along the incoming and outgoing straights, and headings are in degrees relative to the incoming straight. The preview is useful for editing the approach and departure, while the runtime uses its own Hermite tangent scale and clearance checks. [Preview and editor controls](../../src/previous-version/src/tests/corner_waypoint_editor.py#L147-L259) · [Runtime path sampling](../../src/competition/src/prod/robot_core/navigation_global.py#L3399-L3458)

Run `python3 tools/experiments/render_route_geometry.py` to reproduce the journal's reference drawing from the unchanged release configuration. The left panel uses a defined two-sign example and the right panel uses the two relevant signs from the west-bay layout. The drawing calls the release planner to resolve the gates and sample the waypoints. [Drawing generator](../../tools/experiments/render_route_geometry.py)
