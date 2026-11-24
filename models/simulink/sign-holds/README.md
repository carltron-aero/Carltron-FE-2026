# Could we recognize a failed sign vote earlier?

In the obstacle race, the robot may stop at a sign while the camera supplies enough evidence to choose its passing side. In one recorded stop the first ten camera results included three red samples. All ten image patches met the brightness test. An early exposure check would have called for lower gain. Left alone, the controller eventually collected enough colour evidence to choose red at the original gain. That stop matters as much as the eleven where the early check anticipated the gain change the robot actually made.

## What the robot already knew

The initial voting window contains ten samples. Six red or six green samples settle the majority. A third label, OTHER, consumes a place in the window. Once five OTHER samples have arrived, even five subsequent votes of the same colour cannot produce the six required. Mixed red and green votes can also make a majority impossible. This only determines the outcome of the first ten. More images, a rolling vote or a later exposure attempt can still resolve the sign.

We reconstructed each hold from its reported start and target slot, then replayed camera requests, completed classifications, labels and image statistics in MATLAB. The replay writes its forecasts before the scorer reads the controller’s archived responses. Separately, an editable Simulink block consumes one result at a time, remembers its measurement ID and reports what the remaining votes could still change. In a third check we looked for the same evidence in the controller’s own logged sample counts before it issued a decision or retried. [Monitor](reproduced/carltron_first_window_monitor.slx) · [Camera inputs](inputs.json) · [Separate controller observations](outcomes.json)

The existing catalogue covers 88 archived runs. Thirty-five contain 43 recorded holds. Five holds on 14 June establish the timing reference. On 15 June there are 38 holds, of which 35 have a recorded outcome, spanning 30 runs and 11 sign positions. We retained the three unscored holds in the replay. The archive had been examined in earlier work. This is a retrospective comparison across days.

| First-window outcome on 15 June | Recorded | Camera replay agreed | Earlier evidence in controller counts |
| --- | ---: | ---: | ---: |
| Red | 7 | 7 | 6 |
| Green | 15 | 15 | 14 |
| Needed further evidence | 13 | 13 | 13 |

For the 22 colour decisions, the first conclusive camera result preceded the recorded response by a median 0.37 s. Among the 20 with a conclusive earlier planner tally visible, the median lead from that tally was 0.21 s. For the 13 inconclusive windows the corresponding medians were 3.65 s from camera completion and **3.43 s from a recorded controller tally**. All 13 produced this warning before the original response. The controller time uses the earliest bound on the first observed retry or decision and the latest read bound on the earlier tally. These intervals quantify a diagnostic opportunity. Physical time saved by an intervention remains unmeasured. [All stops and time bounds](reproduced/decision-comparison.csv)

![Lead time from the camera and planner evidence, and exposure alerts compared with recorded actions](field-evidence.png)

We shifted hold entry by 40 ms in either direction without adjusting any labels. Each shift changed one first-window answer, yielding 34 agreements out of 35. Even with the nominal start, the tenth camera ID exactly matched the reported final ID in 15 of the 22 simple decisions. Agreement on colour leaves room for differences in the admitted sequence.

## A useful warning and an unnecessary intervention

We applied the preserved exposure evidence thresholds to the first six and first ten camera results as two separate experiments. An advisory requires an impossible first-window majority, too few colour votes and a strict majority of bright or dark samples. The result indicates the direction of a possible gain change. No camera setting or actuator is connected to either replay.

| Nominal start, 35 scored holds | Matched recorded gain changes | Additional alerts | Missed changes | Median lead on matches |
| --- | ---: | ---: | ---: | ---: |
| Check once after six results | 9 of 11 | 0 | 2 | 3.62 s |
| Check once after ten results | 11 of 11 | 1 | 0 | 3.33 s |

All eleven recorded changes addressed overexposure. These runs provide no field validation for an underexposure correction. The additional alert occurred in `2026-06-15_13-30-14-01`, the stop described above. The replay supports reporting an inconclusive window while the existing controller continues gathering evidence. The effect of an intervention on hold duration, chosen side and clearance remains unmeasured. The archives supply controller outcomes but no independent sign-colour or passing-side label. [All exposure checks](reproduced/exposure-comparison.csv)

## Why two 150 ms limits give different answers

The preserved production vote checks the absolute separation between exposure and the LiDAR-derived *query timestamp* on the camera clock. The experimental Simulink handoff also checks the frame’s elapsed age when it offers an image. Applying an elapsed-age check again when the planner evaluates a vote would be another design choice. The archive lets us measure how much that choice could exclude.

The drive log names the last accepted measurement in a reported batch. Matching those IDs back to the camera gives 1,091 distinct named votes. Missing intermediate IDs in a batch stay outside this sample. For 1,011 votes in 39 holds we could bound the camera-to-robot clock offset using independent LiDAR queries from the same run. We left each vote’s own query out, kept the physical constraint that exposure occurred by result completion, and widened the inferred offset by another 5 ms at each end.

At 150 ms, **688** votes were already too old at the earliest possible start of their control update. **11** were young enough through the drive read and **312** had overlapping bounds. The remaining 80 lacked usable clock bounds. Of the 688, **232** were demonstrably young enough at camera completion and expired before control entry. We saw expired votes in all 39 clock-qualified holds, including 28 recorded terminal IDs. These figures evaluate a hypothetical planner-side expiry check. Neither the moment of offering the frame nor its spatial validity is directly observed. [Limit and clock sensitivity](reproduced/freshness-sensitivity.csv) · [Every matched vote](reproduced/vote-timeline.csv)

As a separate timing check, we estimated a single 65.8 ms handoff lag on 14 June using the median of the per-run median lags. On 1,046 later-day named votes, treating completion as immediate gave 62.3 ms median absolute error against the observed command-start midpoint. Including that fixed lag gave 17.6 ms, with 46.2 ms at the 90th percentile. Using the end of the next worker update that started after the camera log row gave 74.2 ms median error. This last event is a conservative proxy for handoff. The worker can already be inside an update and its log can follow publication. These forecasts estimate command timing from historical operating conditions. An observed fresh handoff would require timestamps from the live queue and planner. [Timing results](reproduced/timing-comparison.csv) · [Individual runs](reproduced/timing-by-run.csv)

## Reproduction and scope

From the model directory, run this in MATLAB with Simulink.

```matlab
outputFolder = runRecordedStudies("sign-holds");
```

From this study folder alone the equivalent commands are `runSignHoldReplay(pwd)` and `runSignWindowMonitor(pwd)`. The MATLAB replay uses the observed slot and reconstructed hold-entry clock, with four seconds of subsequent camera requests regardless of when the controller responded. The three unscored runs remain visible because an unobserved decision cannot establish agreement. The model uses real measurement IDs, one count per ID, the production query-age admission threshold, and measured camera result order. Actual stationarity, scene publication and gain changes are observed by the controller and only approximately represented by a camera-only first-window replay. Later attempts contribute to the separate vote-age study. [Source hashes and cohort](provenance.json) · [MATLAB analysis](runSignHoldReplay.m)

The monitor’s simulation clock indexes events. The real timestamps are preserved in the input and numerical comparison. The block ran 43 archived input sequences, all 286 reachable first-window tally states and interface checks covering repeats, invalid events, idle ticks, a full window and reset. The independent checker verified the prefix logic against all 59,049 possible complete label sequences. It also recalculated all 387 camera forecasts, 258 exposure advisories and 1,091 named vote classifications. Run `python check_sign_hold_replay.py . --results PATH` on a fresh MATLAB output directory to reproduce the check. [Simulink receipt](reproduced/monitor-verification.json) · [Independent check](reproduced/independent-check.json)
