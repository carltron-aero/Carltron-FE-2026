# Passing sides across the planned Surprise Rule block

We drove eight layouts in both directions. Candidate 53 parked on 15 of its 16 first starts. We stopped the remaining start during an observation hold on Layout 11 counterclockwise, then repeated the same setup with the revised Candidate 55 detector. The retry completed three laps and parked.

For each completed drive, we interpolate the onboard rear-axle position at the plane through each sign. The sign's original colour and travel direction determine which side of that plane the car must use. We check that the detected planes recur in the same order on all three laps. This tests where the car's recorded axle path passed relative to the layout card. The [separate optical course](../field-evidence/#physical-passing-sides) tests the passing method against an external camera reference.

| Layout | Direction | Candidate 53 first start | Candidate 55 retry | Correct-side crossings |
| --- | --- | --- | --- | ---: |
| 04 | Clockwise | Parked in 34.18 s | — | 21 / 21 |
| 04 | Counterclockwise | Parked in 37.11 s | — | 21 / 21 |
| 05 | Clockwise | Parked in 47.62 s | — | 18 / 18 |
| 05 | Counterclockwise | Parked in 37.49 s | — | 18 / 18 |
| 06 | Clockwise | Parked in 32.98 s | — | 18 / 18 |
| 06 | Counterclockwise | Parked in 33.71 s | — | 18 / 18 |
| 07 | Clockwise | Parked in 31.57 s | — | 15 / 15 |
| 07 | Counterclockwise | Parked in 38.05 s | — | 15 / 15 |
| 08 | Clockwise | Parked in 59.41 s | — | 18 / 18 |
| 08 | Counterclockwise | Parked in 35.99 s | — | 18 / 18 |
| 09 | Clockwise | Parked in 49.75 s | — | 15 / 15 |
| 09 | Counterclockwise | Parked in 33.42 s | — | 15 / 15 |
| 10 | Clockwise | Parked in 36.92 s | — | 18 / 18 |
| 10 | Counterclockwise | Parked in 38.82 s | — | 18 / 18 |
| 11 | Clockwise | Parked in 45.50 s | — | 21 / 21 |
| 11 | Counterclockwise | Stopped during observation hold | Parked in 38.67 s | 21 / 21 |

Across the 16 completed drives, all **288 crossings** agree with the required side. Candidate 53 contributed 267 crossings and the Candidate 55 retry contributed 21. Park times run from the physical start input to the onboard parked confirmation.

## Recalculate the crossings

From the repository root, run this command with Python 3.12.

```sh
python -B tools/experiments/check_field_crossings_and_continuity.py
```

The check matches each run receipt to the recorded application fingerprint and reads the physical direction, bay position and sign geometry. It interpolates crossings between consecutive qualified pose samples of the same continuous segment and rejects large time, position or yaw steps. It then checks the sequence against the layout card on each lap and compares the output with the per-crossing table. Positive axle offset points toward the outer wall.

[Run receipts and source digests](runs.json) · [Qualified pose samples](qualified-poses.csv.gz) · [Per-sign results](crossings.csv) · [Layout cards](../b53/layouts.json) · [Software and configuration](../b53/#repeat-a-field-start)
