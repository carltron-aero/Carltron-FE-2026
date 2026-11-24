# Pillar sightline and colour confirmation

LiDAR gives the car a position for each detected pillar. The colour reader looks in the corresponding sector of the fisheye image. If two pillars appear in the same sector, it can pick up colour from the farther one and assign it to the nearer one. We used the Matrix to vary when the near pillar became visible while keeping both positions fixed. That gave us a reference time for checking whether a colour vote actually came from the target.

We tested two changes. First, we used the camera calibration and the car's estimated pose to find where the lower face of the LiDAR target should appear in the image. A vote needs colour evidence there. Second, if the face is still hidden, the car can move closer at up to 0.13 m/s on a straight. It requires a recent LiDAR return and uses the smaller of the mapped and measured distances when checking whether it has room to stop. The original stationary vote window still decides the colour. If the range reference drops out, the car holds. [Colour registration](camera/registered_colour.py) · [Approach policy](../sightline_candidate.py)

We froze six matched scenarios before evaluating this candidate. They vary direction, colour, lighting, layout, sensor timing and speed. Four ask whether the car confirms colour, completes the required passes and parks. Two ask whether it holds without committing or crossing when a colour observation is unavailable within the assumed reserve. The same Simulink plant and independent geometry scorer are used for both versions. We require at least 15 mm of modelled separation from pillars and walls. A commitment before a correctly observed post-reveal exposure could reach the planner fails the comparison even if the car parks. [Case definitions and scorer](compareSightline.py)

| Expected response | Archived planner | Registered colour and bounded approach |
| --- | ---: | ---: |
| Confirm, pass correctly and park | 1 of 4 | 4 of 4 |
| Hold without confirming or passing | 0 of 2 | 2 of 2 |

In the three delayed cases that allowed passage, the archived planner stopped in one and took the wrong side in the other two. It also made an unsupported commitment and passed in both cases intended to end at a hold. On the normal approach both versions completed in 55.22 s with the same crossing and clearance results. These are six selected stress cases. They estimate behaviour under those defined conditions. [Frozen inputs](results/sightline-frozen-fixtures.json) · [Case-level scores](results/sightline-paired-scores.json)

In the clockwise test with a green pillar, the reference committed to red at 12.8 s, before the camera reveal. It parked after making 9 of 12 correct passes. The candidate rejected 37 pre-reveal colour readings, reached the 310 mm line, committed to green at 14.6 s, made all 12 correct passes and parked. At that target the minimum modelled clearance increased from 87 to 101 mm. The minimum at any pillar on the course fell from 76 to 44 mm, and the mission took 5.17 s longer. These differences include the change in lane selection as well as the time spent approaching and confirming.

![First passage and colour decisions in the matched clockwise mission](results/clockwise-sightline.png)

We also exercised the registration check on image regions from one saved onboard approach, with synthetic pillars projected onto the recorded background. The bearing reader classified all 20 red and 20 green insertions. With the registration check, 17 of each colour were still accepted. All 20 blank cases stayed unclassified in both versions. The additional rejections show that registration tolerance matters. This replay does not measure physical pillar detection rates.

## Paired colour readings on the moving car

We used the Matrix to put the same sightline problem in front of the onboard detector during a drive on the real mat. The test build inserted a near green target into the obstacle detector's LiDAR copy, delayed its appearance in the camera, and projected a farther red object into the same image sector. Both colour readers evaluated each augmented exposure against the same LiDAR target. The bearing reader supplied the live planner, and we logged the projected-face reader in parallel.

| Condition at the exposure | Exposures | Bearing reader | Projected-face reader |
| --- | ---: | --- | --- |
| Green face still withheld, red vote returned | 7 | Red | No colour vote |
| Green face still withheld, no vote returned | 33 | No colour vote | No colour vote |
| Green face visible | 38 | Green | Green |

The projected-face check withheld all seven votes borrowed from the farther object and retained every green observation in this drive. The live planner eventually confirmed green, and Optical Motion Tracking placed the rear axle about 196 mm left of the virtual target at the first passage. [Reference exposure log](results/live-sightline-paired-exposures.csv)

For the next drive we moved the red distractor 50 mm farther sideways so it remained in the camera reader's search sector as the car slowed. We enabled the projected-face reader as the planner's colour input and still logged both outputs on each exposure. Before the green face appeared, the bearing reader reported red on 33 of 38 exposures, and the projected-face reader returned no colour on all 38. Both read green on all 38 exposures after reveal. The planner's first confirmation used 12 registered green observations, all captured and received before it made the decision. Optical Motion Tracking measured rear-axle passes 198, 202 and 202 mm left of the virtual target, and the robot parked. [Active-build exposure log](results/live-sightline-corrected-exposures.csv) · [Run metrics and recording audit](results/live-sightline-corrected-summary.json)

![Onboard colour readings, first planner commitment and the three rear-axle passes measured by Optical Motion Tracking.](results/live-sightline-decision.png)

The moving test shows which observations the revised reader gave the real planner and where the car passed. It used virtual pillars and the existing approach policy. The matched Simulink missions measure what happens when both the colour reader and approach policy change together. [Onboard source and fixture settings](onboard/README.md) · [Verify the decision and passes in MATLAB](../../REPRODUCE.md#verify-the-moving-car-result)

## Isolating the cause

We ran each change independently on the three delayed courses. Registration alone held in all three. The bounded approach alone parked in all three, including one that made 12 correct passes after an unsupported colour commitment. The combination was the only tested policy that passed all three checks with a supported commitment before the first target crossing. [Component comparison](results/sightline-component-scores.json)

We also reconstructed the early colour readings from the saved positions and removed other pillars from the rendered image one at a time. One background pillar was sufficient to reproduce the bearing reader's vote in each of the 21 tested exposures from seven mission traces. The projected-face check rejected the unrelated vote in all 21. [Counterexample finder](findColourCounterexamples.py) · [Retained pillars and vote records](results/sightline-colour-counterexamples.json)

![Reconstructed camera exposures with the background and target pillars varied independently](results/sightline-counterexample.png)

## Recovery beyond the last confirmation attempt

The original 300 mm development case remained stopped even with the registered colour and bounded approach. We separated the range to the visible surface from the range to the mapped slot centre in the Simulink braking guard. That let the car reach the reveal line, where it received registered colour votes. By then the standard confirmation attempts were exhausted. A further development version allowed one rearm when the car was nearly still and a fresh, registered vote was available. It committed to red at 21.15 s, made 12 of 12 correct passes, and parked with 85 mm minimum pillar clearance. This was a separate rerun of the known case. The six matched pairs above used the earlier candidate. [Development recipe](results/sightline-rearm-development.json)

We then withheld command authorisations for 180 ms on that approach. The Simulink trace recorded 13 expiry ticks with braking and no motion authority. The owner resumed after authorisations returned, and the candidate completed all 12 correct passes and parked. With the camera target withheld throughout the other test, the candidate held without committing, crossing or rearming. [Fault recipes](results/sightline-rearm-fault-cases.json) · [Fault scores](results/sightline-rearm-fault-scores.json)

The recovery comparison runs against the archived controller in Simulink. The moving test exercised the colour registration alone in an isolated build. Transfer of the bounded approach and rearm depends on image registration, attainable approach speed and stopping reserve.

## Reveal distance and delivery delay

We held the clockwise green-pillar scene, seed, LiDAR timing, vehicle parameters and controller fixed. We changed the camera reveal line, measured ahead of the rear axle, and the delivery delay added to the resulting observation. These six cases use the candidate from the frozen pairs. They use a single course, with the later rearm and surface guard disabled.

| Camera reveal line | 90 ms delivery delay | 180 ms delivery delay |
| --- | --- | --- |
| 240 mm | Hold before reveal | Hold before reveal |
| 280 mm | Hold before reveal | Hold before reveal |
| 320 mm | Confirm green, 12/12 correct passes, park in 67.28 s | Confirm green, 12/12 correct passes, park in 67.82 s |

The four holds finished the 110 s simulation window without committing to a colour or crossing the target. The closest target clearance was 146.4 mm. For the two completed cases, the reveal occurred at 13.70 s. The first eligible green vote was delivered at 13.79 and 13.88 s, and the planner committed at 14.40 and 14.60 s respectively. Target clearance was about 101 mm in each. The minimum pillar clearance elsewhere on the course was 45.3 and 43.9 mm. The wall clearance was about 29.4 mm. MATLAB independently checks the pass or hold, colour timing and motion authority from the saved traces. Clearances come from the geometric scorer. [Frozen six-case grid](results/sightline-boundary/boundary-fixtures.json) · [Case-level results and traces](results/sightline-boundary/)

These samples bracket a change in behaviour between 280 and 320 mm. Establishing the actual limit requires more samples, different courses and a matched vehicle test. The added delays are defined test inputs. The [recorded camera timing study](../../sign-holds/README.md) measures a separate handoff on the robot.

## Reproduce the comparison

Use MATLAB with Simulink and a supported Python interpreter containing NumPy and OpenCV. Set the current MATLAB folder to this directory. The runner saves the fixture recipes, trajectory and sensor CSVs, native model and scored outcomes in the chosen output directory.

```matlab
environment = pyenv;
out = fullfile(tempdir,"carltron-sightline");
runSightlineComparison(environment.Executable,out,"late_cw")
```

Use `"all"` to run all six matched pairs.

Use `runSightlineBoundary(environment.Executable,fullfile(out,"visibility-boundary"))` to regenerate the grid.
