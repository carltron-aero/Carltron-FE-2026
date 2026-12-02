# Open and Obstacle field qualification

## Open placement campaign

We moved the inner barrier to build six arrangements with 0.60 m and 1.00 m corridors. Within each arrangement we varied the starting side and row where applicable and drove in both directions. Each row in the [Open ledger](data/open-field-qualification.json) pairs the planned placement with a finished run and the hash of its recorded field setup. The timer starts when the physical input is accepted and uses the controller's Open Challenge ranking time. Positioning drives between trials have a separate ledger. Stops and repeats are retained alongside completed placements, so the 64 is a count of covered placements.

The campaign spans successive controller builds. The final six on the centred 1.0 × 1.0 m island used `open-2026-12-01-handoff60-421f30b0`. The ledger records the digest of that Pi package. Across the six runs the car classified the direction and all four 1.00 m gaps correctly. On the one-narrow arrangement, 79 of 80 corridor decisions were ready before the slowdown point and all 80 were ready by route commitment. The closest decision had 113 ms of lead before commitment.

## Clockwise Obstacle repeats

We used a seven-sign development course with a south parking bay, labelled Layout 01 in the development ledger. The short green sign on the west side replaces a red sign, so its required passing side is right. The drawing gives all seven positions. The later Candidate 53 campaign uses its own numbered layout cards. [Seven-sign development course](../figures/obstacle-qualification-layout-01.png) · [Candidate 53 layout cards](b53/layouts.json)

| Powered version | Starts recorded here | Trigger to first movement | Trigger to parked |
| --- | ---: | ---: | ---: |
| Prewarmed sign pipeline | 1 | 2.061 s | 29.88 s |
| Concurrent startup and shorter brake release | 2 | 1.136–1.137 s | 29.00–29.12 s |
| Revised lane slowdown and single reverse staging movement | 2 | 1.119–1.123 s | 28.24–28.29 s |
| Optional 1.40 m/s straights on laps two and three | 1 | 1.112 s | 27.76 s |

In both runs of the parking revision, the controller completed three laps and locked all 12 gates. A live detector publication classified the west sign as green and 50 mm tall. The planner used the effective red instruction and locked the inner lane. Both events are recorded on the onboard clock. During the final reverse turn, the car's pose and calibrated outline put the minimum divider gap at 31–36 mm. This is an onboard clearance estimate. The 1.40 m/s straight profile was a separate trial. It saved 1.18 s across laps two and three, with the corner target kept at 1.00 m/s. The ledger records the builds and both speed settings. [Obstacle timing and sign decisions](data/obstacle-layout01-qualification.json)

## Pack voltage and Open drive response

Two LP-E6-format packs feed the car in series. We measured approximately 8.4 V per pack at the start of one Open session and 6.6 V per pack at shutdown about three hours later. Spot checks in between showed a gradual decline. The Pi recorded the physical starts on the 1.4 m layout between 87.7 and 126.1 minutes of uptime. Linear interpolation of the manual endpoints estimates about 15.1 V across the two packs at the first start and 14.3 V at the last. [Recorded uptime and voltage calculation](field-evidence/#pack-voltage-during-the-open-block)

For a comparison with fixed field geometry, we used the first and last three runs in each direction on the 1.4 × 1.4 m island. We matched laps two and three by physical corner and path segment in Optical Motion Tracking. The clockwise runs applied more motor duty later in the block and arrived at the same corners more slowly. Counterclockwise runs also applied more duty, with a smaller change in entry speed. The voltage estimate puts the two groups in the discharge session. The corner comparison uses measured speeds and logged duty.

| Direction | Median applied duty, early → late | Matched change in corner-entry speed | 95th-percentile corner error, early → late |
| --- | ---: | ---: | ---: |
| Clockwise | 71.2% → 76.0% | −0.07 m/s | 43 → 34 mm |
| Counterclockwise | 73.5% → 75.2% | −0.02 m/s | 33 → 26 mm |

The last three clockwise runs spent 61–73% of settled driving at the 76% motor-duty ceiling. Their two settled laps took about 0.27 s longer. Steering response delay stayed in the 72–80 ms range across the early and late direction groups. [Matched-window results and measured endpoints](data/open-field-qualification.json) · [Matched pack-change trials](drivetrain.md#battery-comparison)

## Recount the results

From the top-level folder, run `python -B tools/experiments/check_field_qualification.py`. It checks coverage by arrangement and direction, recounts the documented stops and retries, and compares Obstacle launch and parking phases. For the two matched Obstacle runs it checks the order of the detector publication and the logged lane decision. The JSON files also retain source checksums so the extracts can be tied to the original recording set.
