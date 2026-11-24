# Camera and LiDAR timing

We use the LiDAR to find a pillar and the camera to identify its colour. The images and scans arrive independently, so a colour result can reach the software before the scans needed to corroborate its position. We investigated whether it was worth keeping that result eligible for a second check. The image can still be useful on the next planner tick, but any extra wait also lets older scan evidence expire.

## Recorded confirmations

We examined 88 archived Obstacle runs from the validation campaign. Across 33 runs, we matched 38 camera results to a recorded confirmation with the same measurement ID, slot and colour. The median request-to-result interval was 27 ms. From the result to the logged confirmation took a further 109 ms at the median. This second interval includes waiting for other observations and subsequent processing.

We reconstructed when scan evidence appeared in the logs. Each raw detection in the same slot had to match a processed scan by ID and sweep midpoint. We treated it as available once both rows had been logged. The check required two distinct sweeps within the previous 320 ms, with the newer midpoint at most 180 ms old. We evaluated the same condition at the first drive sample after the colour result and 50 ms later, the interval used in the Simulink experiment.

| Scan support for the same slot | Matched confirmations |
| --- | ---: |
| Qualifying pair at both checks | 7 |
| Pair at the first check only | 5 |
| Pair at the later check only | 7 |
| No pair at either check | 19 |

![Camera timing intervals, scan pair availability versus wait time, and the scan and result times for a recorded right-side pillar](../figures/recorded-sign-timing.png)

*The lower plot follows one validation run. At 8 ms after the colour result, only one of the highlighted scans was present in both logs. At 58 ms both were present, and the original program recorded the confirmation at 102 ms.*

All seven later-only pairs appeared before their original confirmations. Five first-only pairs aged out over the same interval. Together these observations support checking immediately and waiting only if the first check lacks support. The timestamps identify when we could reconstruct a usable pair. The logs do not identify exactly which scans the planner consumed when it recorded each confirmation.

## Simulink comparison

We held the planner, vehicle model, starting pose and sensor fault schedule fixed for each comparison. When the first check has no scan pair, the revised observer can retain an eligible image for one additional 50 ms planner tick. It retains the original exposure time, applies the same age and pose checks and drops the pending result if a newer image for the slot arrives. The recheck gives the scan evidence time to arrive without extending the image age limit or counting the image again.

Four matched approaches with both camera and LiDAR delays timed out with the original release policy and passed the sign on the correct side with the recheck. The short-sign case still held when the scan plane passed above the sign. Blank, decoy and stale-scan controls still produced no sign publications. The recorded timing supports investigating the recheck on the robot. It leaves the effect on physical passing performance and clearance open.

## Recording the inputs to a decision

The validation logs record when scans become available. We added an optional trace to follow each observation through confirmation. It records the sweep that prompts the colour query, the scan snapshot available on each planner tick and the measurement IDs of the votes used in the decision. That lets us distinguish the age of the image from the age of the scan evidence. The audit uses the independent camera and planner clock samples to bound image age where the alignment is consistent.

In the packaged test, three fabricated camera results led to one red confirmation. The audit recovered all three vote IDs and their triggering scans. The controller requests were identical with the recorder enabled and disabled in this fixture. Separate tests rejected a truncated trace and one with dropped records. The recorder measures the existing confirmation policy. The conditional recheck described above was tested separately in Simulink.

## Reproduction

From the repository root in MATLAB R2026b, run the following to recalculate the medians and check the scan-pair identities from the [derived log records](../../tools/experiments/sign-timing/recorded-timing.json).

```matlab
addpath(fullfile(pwd, "tools", "experiments", "sign-timing"))
verifyRecordedSignTiming(fullfile(pwd, "tools", "experiments", "sign-timing", "recorded-timing.json"))
```

The [verifier](../../tools/experiments/sign-timing/verifyRecordedSignTiming.m) works from the matched rows and scan timestamps. The records include the run and measurement identifiers and source hashes. Rebuilding those joins requires the raw recordings.

The runtime audit uses Python 3.12 and the included [synthetic trace](../../tools/experiments/sign-timing/synthetic-obstacle-chronology.jsonl). It reports four scan snapshots, four planner ticks and one red confirmation. The trace has no Linux camera-clock observation, so image age is unresolved.

```bash
python tools/experiments/sign-timing/check_sign_timing_log.py tools/experiments/sign-timing/synthetic-obstacle-chronology.jsonl
```
