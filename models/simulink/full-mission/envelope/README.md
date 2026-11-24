# Preserving room to recover from a late sign

The whole-mission model can separate two failures that look the same from the finish. A robot may stop in time to avoid contact, yet stop too close to the sign for its retreat planner to authorize a move. Continuing to wait for a colour cannot create that space. We tested whether a range-only observation could lower the approach speed while there was still enough room to stop and reverse.

## A speed limit from stopping distance

The [Simulink block](../carltronCommitmentCap.m) receives forward range from an unclassified return, the current command and whether colour has been committed. It subtracts the **196.8 mm** forward body extent, the circumscribed radius of the **50 mm** square sign and a **10 mm** geometric allowance. The result gives the longitudinal distance (d) available before that conservative front plane. For a speed (v), the model reserves (v	au) for delay and (v^2/(2a)) for braking. The block limits the requested speed to the positive solution, (sqrt{(a	au)^2+2ad}-a	au), using (	au=0.25) s and (a=2.1) m/s² as design assumptions.

The coarse channel produces a synthetic forward projection only when the object is within its tested range and view limits. The frozen tracker still needs its own observations and camera votes to confirm a colour and pick a lane. The block only reduces an already authorized forward speed. Braking, reverse and expiry commands pass through unchanged. The candidate never assigns a passing side or requests a recovery. The archived planner must do both from the pose the vehicle actually reaches.

![Screening grid and the native comparison of the 28 cm first-sight case](verification-map.png)

*The upper panels use the fast Python screening port. The lower panels show native Simulink trajectories on the same late green sign case. Diamonds mark when the onboard planner commits the colour.*

## What the cases establish

We screened **32** cases crossing four first-sight thresholds, four added camera delivery delays and two control policies. Modeled deceleration was 2.4 m/s² in that grid. The baseline completed **8 of 16** cases, and the speed-cap candidate completed **12 of 16**. The extra completions came at 28 cm across the four tested delays. Both policies completed at 32 and 36 cm and held at 24 cm. The [native runs](envelope-score.json) reproduced the outcomes, elapsed times and cap activity in all **7** cases shared with the two screening matrices.

| Native comparison | Baseline | Speed-cap candidate |
| --- | --- | --- |
| Late green at 28 cm, 240 ms added colour delay | Held before first pass. 36.0 mm clearance at colour commitment. | All three legal passes and parked in 54.43 s. 73.7 mm at commitment. |
| Mirrored red at 28.5 cm, 180 ms delay and 2.0 m/s² braking | Held before first pass. | All three legal passes and parked in 56.23 s. |
| Green at 24 cm, 360 ms delay | Held in screening. | Native model held through 110 s with 66.9 mm minimum sign clearance. No colour commitment. |
| Green at 28 cm, 240 ms delay, first two coarse returns omitted | Candidate held when the coarse channel could first return at 32 cm. | At 36 cm, the same candidate completed in 54.30 s. |

The 28 cm green baseline's retreat check rejected its stopped pose. The cap started at 7.15 s, before colour commitment at 8.70 s. It limited 80 10 ms ticks. After the original controller recovered and passed the sign, the narrowest body-to-sign gap during the full mission was 19.4 mm. That is a different quantity from clearance while stopped at the commitment point.

The raw channel is sampled on the 50 ms observation step in this model. The missed-return experiment removes the first two eligible samples while leaving the remaining channel intact. This determines what to check on the real detector, including when its first usable range arrives and whether successive returns go missing. It leaves mixed clutter, angular error, current sensor noise and body slip to physical qualification. The controller's original envelope continues to determine whether reverse is admissible. The 24 cm test illustrates the limitation of keeping clearance when colour is still unavailable.

## Reproduction

Open the parent model directory in MATLAB R2026b and select a Python 3.12 installation with NumPy. Each scenario file can be modified to change first-sight distance, added colour delivery delay, modeled deceleration, and omitted range samples.

```matlab
env = pyenv;
root = fullfile(tempdir,"carltron-envelope");
runMissionLab(env.Executable,fullfile(root,"matched"),"envelope/native-envelope-cases.json");
runMissionLab(env.Executable,fullfile(root,"mirrored"),"envelope/native-challenge-cases.json");
runMissionLab(env.Executable,fullfile(root,"missed"),"envelope/native-raw-cases.json");
```

The [native model](../results/carltron_mission_lab.slx) logs the original authorized and final speed requests on every tick. The [independent scorer](../score_envelope.py) checks the held versus completed outcomes, all three crossings, body separation and the stopping formula on every capped tick. The [screening code](../scout_envelope.py) uses a Python port of both Simulink blocks to explore the grid quickly. This screening and the native confirmation have separate scores. The scorer checks agreement on shared cases.

```text
python scout_envelope.py grid --workers 4
python scout_envelope.py raw --raw-cue --workers 4
python score_envelope.py grid/screening.json envelope-score.json MATCHED MIRRORED MISSED --raw-screening raw/screening.json
```

To check the supplied outputs without rerunning the simulations, use the archived inputs and traces.

```text
python score_envelope.py envelope/screening.json checked.json envelope/native/matched envelope/native/mirrored envelope/native/missed --raw-screening envelope/raw-screening.json
```

[Per-case results and raw-cue sweep](envelope-score.json) · [Native matched cases](native/matched/mission-results.json) · [Mirrored and close cases](native/mirrored/mission-results.json) · [Missed-return cases](native/missed/mission-results.json)
