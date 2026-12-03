# 6. Open and Obstacle validation

[Engineering journal · Contents](../../README.md#journal-contents)

We needed to know whether the car could put the whole Obstacle sequence together across repeated starts, from identifying the direction to choosing each passing side and parking. It completed **103 of 105 full Obstacle drives** in the live-sign campaign. Every drive began at the physical start switch. The onboard LiDAR classifier selected Obstacle mode and determined the driving direction. The car then found the signs, identified their colours and chose its own passing sides. It finished 60 of 61 clockwise drives and 43 of 44 counterclockwise drives. A finish meant three laps and a confirmed park. These runs used our German Final parking sequence, which reversed the car into the bay perpendicular to the wall. The two timeouts showed that the car could stop safely after losing its position but needed a better way to resume. The current controller retains the colour-to-lane decision and resumes once it qualifies a fresh LiDAR reference. [Startup and completion tally](data/physical-start-campaign.json)

For the International Final, we developed a parallel finish. This uses the same stop alongside the bay to start a different reverse manoeuvre, which turns the car into the bay and leaves it aligned with the wall. The Surprise Rule field campaign recorded **32 three-lap finishes with parking across 11 layouts**. In separate tests with the current motor, **112 of 119 approach-to-park attempts** finished with the entire car inside the bay. [Surprise Rule qualification](international-integration.md#surprise-rule-field-qualification) · [Standalone parking trial results](parallel-parking.md#recorded-bay-test-outcomes)

A finish tells us that the sequence worked on that drive. To find out how much of the route planner we had exercised, we also counted the transitions between straights. Passing outside the last sign on one straight and inside the first sign on the next can require a lane change through the corner. Moving a sign on the opposite side of the mat leaves that corner unchanged. We recorded those two kinds of evidence separately so we could choose the next layout for the transitions it added.

| Record | What we count | What it establishes |
| --- | --- | --- |
| Full-run validation | 32 Open and 105 Obstacle drives | Complete-run outcomes. All 32 Open runs finished, and 103 Obstacle runs completed three laps and parked. |
| Saved FE Test Suite export | 26 passing Open records and 78 Obstacle setup records | Coverage of the planner's layout classes, including two Obstacle records marked as issues. |

The two archives use different identifiers. We use the run logs for results and the saved planner records for layout coverage. [International integration trials](international-integration.md)

## Obstacle layout coverage

We built the FE Test Suite to organise the next test while we were still at the mat. The browser shows the current layout, the walls or signs to move, and the directions and starts to run. The planner gives most weight to layouts that add untested combinations and subtracts a cost for each physical change. It also keeps issues available for retesting. That helped us spend more of a session driving cases that added evidence, with fewer changes to the field. We used the suite throughout the 32 Open and 105 Obstacle validation runs.

We updated the suite for the International Final and made it available for any team to use in the browser. It draws Open and Obstacle rounds under the international rules, including layouts with two traffic signs on a straight. With the optional Surprise Rule enabled, it marks the modified sign and shows which side the car must pass on. The German rules remain available for practice. [Use the FE Test Suite](https://carltron-aero.github.io/fe-test-suite/) · [Release and source code](https://github.com/carltron-aero/fe-test-suite/releases/tag/v1.1.0)

In the Obstacle test planner, each sign is identified by its colour, its row across the straight and its gate along the straight. We classify a corner by the pair of sign positions and colours on either side of it. Driving the same physical pair in either direction counts as the same pair in the campaign. Departures from the start zone are separate cases for each direction because they change the first sign the car encounters. For the one-sign-per-straight campaign, this reduces 10,368 physical layouts and 27,648 legal layout, direction and start combinations to 150 corner-pair classes and 96 directional zone-start classes. [Coverage rules and calculation](REPRODUCING.md#recalculating-planner-coverage)

### Worked layout from the test suite

The saved layout `GI3-GI1-RO1-RO2` puts a green sign in the inner row at gate 1 on straight B and a red sign in the outer row at gate 1 on straight C. The export records a pass in both bay-start directions. Clockwise the car meets B before C. Counterclockwise it meets C before B. Both runs cover the same physical B–C pair. The clockwise and counterclockwise zone starts add different departure cases. The export records one issue and one pass for the counterclockwise zone start on this layout. It does not identify that issue with a particular telemetry run. [Saved setup and results](data/june-planner-coverage.json)

![FE Test Suite layout GI3-GI1-RO1-RO2 with the physical B–C corner marked for the two travel directions](../figures/june-planner-worked-layout.svg)

*The arrow shows the clockwise order around the shared corner. Sign markers are enlarged for legibility.*

### Coverage achieved

The saved planner export contains 78 Obstacle records across 25 physical layouts and 74 distinct layout, direction and start combinations. Both directions and both start modes appear. Two records are marked as issues. The nine classes associated with those setups also appear in passing records. A class appearing in a passing record counts as covered, while the attempt history retains the issues.

| Obstacle class | Appeared in a passing record | Planner target |
| --- | ---: | ---: |
| Corner between two ordinary straights | 50 | 78 |
| Corner adjoining the start straight | 50 | 72 |
| Clockwise departure from the start zone | 21 | 48 |
| Counterclockwise departure from the start zone | 16 | 48 |
| Total | 137 | 246 |

![Coverage of ordinary corners, start-straight corners and zone starts in both directions](../figures/june-planner-coverage.svg)

*The triangular panel counts each unordered pair once. The sign codes use red or green, inner or outer, and gate 1–3. RI2 is a red sign at gate 2 in the inner row.*

Zone starts were the main gap in the saved Obstacle coverage. A passing record covered 100 of the 150 corner-pair classes, compared with 37 of the 96 directional departures.

For Open, the planner tracks corridor widths, the width pairs before and after a corner, driving direction and the zone start. The saved export covers 23 of 23 planned classes in 26 passing records across 10 physical layouts and 20 layout-and-start variants. The planner export contains setup results and the telemetry archive contains complete runs and times. They have different totals and no shared run identifier, so the coverage denominator and the run-completion denominator each come from their own archive. [Coverage reproduction](REPRODUCING.md#recalculating-planner-coverage)

## Validation runs

All 32 Open validation runs in this campaign finished. The car measured corridor widths on lap one and changed lanes where it had space. In Obstacle, **103 of 105 runs** completed three laps and parked after choosing a route from live sign detections. The median time to the three-lap stop command was **36.4 s**. The other two runs hit the time limit. [Check the results from the saved runs](../../REPRODUCE.md#check-the-published-results-on-a-desktop) · [64-placement Open qualification](international-integration.md#open-field-qualification)

![Recorded driving times for individual Obstacle runs, grouped by test phase, with confirmed finishes marked](../figures/june-obstacle-validation.svg)

*Each dot or cross represents one Obstacle drive. The horizontal lines mark the phase medians. The phase totals include drives with no recorded time and six development times above 120 s.*

Complete runs rose from 38 of 202 in development to 116 of 163 in integration and 103 of 105 in validation as we refined the car and drove different layouts. [Parallel-parking field runs](international-integration.md#physical-signs-and-bay-dividers)

### Validation settings

The records for the 105 Obstacle runs contain 13 different lists of startup settings. Some lists explicitly set values the program already uses by default. Some repeat a setting, in which case the last value wins. We applied the argument parser for the campaign build to determine the effective settings. The 13 lists reduce to seven distinct configurations. All 51 runs with the campaign defaults reached the three-lap-and-park condition.

| Profile | Effective change from the published defaults | Three laps and parked |
| --- | --- | ---: |
| P1 | Published defaults | 51 / 51 |
| P2 | Allowed wall-match error on a single axis raised from 0.12 to 0.18 m | 23 / 24 |
| P3 | P2 with detailed wall-correction diagnostics at 20 Hz | 21 / 22 |
| P4 | P3 with the collision-check yaw-rate ceiling raised from 60 to 100°/s | 4 / 4 |
| P5 | P4 with the hard-stop check extending 0.24 m instead of 0.22 m | 2 / 2 |
| P6 | P4 with one hard-zone scan hit required instead of two | 1 / 1 |
| P7 | P4 with the collision warning depth reduced from 0.30 to 0.26 m | 1 / 1 |

The two timeouts occurred under P2 and P3. The layouts and field conditions changed alongside the settings, and the manifests carry no source commit. The profiles show what we exercised according to the archived parser. A controlled threshold comparison would hold the layout and field conditions fixed. [Saved arguments and parser check](REPRODUCING.md#matching-the-validation-settings)

## OTOS contamination

Both timeouts happened after one lap on the same dusty field. The log showed that recent wall scans had supplied no usable position correction in at least one direction. The controller stopped and widened the search to recover its field position. In the campaign build, five of the last six scans had to agree with the map within limits on both axes before the hold could end as settled.

Neither run logged any settled scans. The hold could also end on a timer, and in both cases it did so after about six seconds. The car then resumed normal guidance without a recovered wall reference. The near-field LiDAR guard subsequently triggered braking, and the recovery logic commanded reverse. In the P2 run that cycle repeated, and the log ends during the fourth braking episode. [Recovery trace and counting method](REPRODUCING.md#checking-the-two-recovery-traces)

![Applied motor duty and command phases after the localisation hold in the two validation timeouts](../figures/june-recovery-traces.svg)

*Shading identifies the commanded state. The solid line shows signed drive duty. Zero drive duty can coincide with active braking. The dashed line marks timer release and the dotted line marks the final logged sample.*

| Run | Hold duration | First LiDAR brake after guidance resumed | Brake / reverse episodes in saved trace |
| --- | ---: | ---: | ---: |
| P3 | 6.02 s | 2.54 s | 1 / 1 |
| P2 | 6.01 s | 2.23 s | 4 / 3 |

An Open run gives us a comparison from the same period. Its hold cleared after about two seconds with six settled scans, and the car completed the laps. Another Open run braked, reversed and crept before returning to normal driving. These runs show how the logged reasons let us distinguish a recovered position from a timed release. [Recorded Open interventions](open-layout-matching.md#recovering-during-an-open-run)

After each Obstacle timeout we found a particle lodged at the floor sensor's optical window. Cleaning it restored its expected behaviour. We added a window check before runs, and the traces showed why cleaning alone was insufficient as a recovery strategy. A timer could release propulsion while localisation was still invalid. The current controller checks the age of the last usable wall fit and lets the car bridge missing optical travel only while other motion cues still qualify. The later floor-sensor experiments also isolate mounting height as a separate source of under-reading. [Later controller checks](../architecture.md#time-limits-and-recovery) · [Floor-sensor tests](localisation-development.md#choosing-the-floor-sensor-height)

[Continue in the journal · 7. Localisation at driving speed](../../README.md#7-localisation-at-driving-speed)
