# Combined competition application and field evidence

## Field application

The competition application selects the challenge, direction and start pose from onboard measurements. Open uses the wall map and lane discovery. Obstacle adds RGB and two depth streams to the LiDAR map and plans the return to the physical bay. Both modes use the physical start input. Candidate 53 supplies the fixed-build campaign. Candidate 55 supplies the two short-sign repeats with the revised detector. [Applications and field procedure](b53/)

## Desktop development checks

The later startup and active dual-OTOS changes are covered by six desktop checks with substituted inputs. The checker verifies the archived development files, library headers and launcher configuration. [Desktop test source](../../tools/check_combined_package.py) · [Run records](data/combined-obstacle-qualification.json)

| What the check establishes | Evidence |
| --- | --- |
| The launch package matches the journal's runtime and boot files | File digests, native library headers and extracted launcher configuration |
| The state machine waits for a new press and handles odometry loss | Six desktop checks using the packaged implementation |
| The two installed sensors can follow straight-line motion at race pace | Synchronized speed readings from two powered field drives |
| The car discovers the layout and returns to the bay | The individual field builds and outcomes below |

## Obstacle layout transfer

The International Final Surprise Rule campaign recorded **32 three-lap finishes with parking across 11 layouts**. Across the eight-layout qualification block, all 89 checked gate decisions matched the required passing side, including 15 at modified signs. During these tests, the controller used the primary OTOS for steering while we recorded the secondary OTOS on the same clock. [Field campaign and run ledger](b53/#full-obstacle-field-campaign) · [Per-run telemetry](data/combined-obstacle-qualification.json)

On Candidate 53, the clean counterclockwise repeat on Layout 01 took **14.89 s through discovery** and **38.78 s from the physical input to parked**. A preceding repeat took 43.79 s with two observation holds. On Layout 08 excessive braking in the bay departure and join pushed the finish to 59.41 s. The three timed laps and park still completed. Those traces show where a repeat can spend time before it reaches its settled route.

## Checking the second floor sensor at race pace

We recorded both floor sensors on the same clock during the clockwise and counterclockwise runs on Layout 01. Before allowing the second sensor to influence steering, we wanted to see whether it could still measure motion on the fast straights. We matched each admitted primary speed reading to the nearest secondary reading within 8 ms. We kept readings where both sensors reported an absolute yaw rate of at most 20 degrees per second, which reduces differences due to rotation. We compared the magnitudes of the reported speeds.

| Primary speed | Clockwise, secondary ÷ primary | Counterclockwise, secondary ÷ primary |
| --- | ---: | ---: |
| 0.20–0.50 m/s | 0.985, 274 pairs | 1.012, 353 pairs |
| 0.50–0.90 m/s | 1.009, 192 pairs | 1.012, 394 pairs |
| 0.90–1.10 m/s | 1.008, 357 pairs | 1.014, 350 pairs |
| 1.10 m/s and above | 1.014, 332 pairs | 1.015, 399 pairs |

Values are median speed ratios. Across the 731 highest-speed pairs, every secondary reading exceeded half the primary speed. These are repeated measurements within two drives. Both sensors measured the same motion while the primary alone supplied the field controller's odometry. The check measures agreement between the sensors on low-turn segments. [Recount the readings and inspect the capture provenance](otos-pair/)

## Resolving one short sign assigned to two positions

The camera can see the same short sign in the image areas projected for two nearby field positions. On Layout 03, Candidate 53 placed one 50 mm green sign in both the 40 cm and 60 cm rows and held at the east corner. In a replay of the recorded images, the centre of the 40 cm seat had 99–100% green coverage on three frames. The competing position had 17–31%, and the depth camera saw through it. Candidate 55 uses both cues to choose between the positions when the evidence agrees. The existing observation hold handles unresolved cases. [Decision and acquisition records](b53/signals/)

We repeated the comparison on two physical layouts with the parking bay dividers in place. In both repeats, the detector reported the competing positions again and then chose the 40 cm position. The 50 mm green sign had to be treated as originally red. In clockwise and counterclockwise travel, that required different lanes relative to the walls.

| Layout | Candidate 53 close-sign hold | Candidate 55 selected the 40 cm position | Time from selection to required lane lock | Candidate 55 confirmed parked |
| --- | ---: | ---: | ---: | ---: |
| 03 clockwise | 13.05 s | 12.99 s | 1.07 s | **34.99 s** |
| 11 counterclockwise | 9.13 s | 8.64 s | 1.68 s | **38.67 s** |

Times are from the physical start button except in the interval column. The onboard logs give the lane lock and park timestamps. We checked the physical passing sides in the field footage against the layout cards. Using the field's tracking markers for scale, we estimate minimum gaps of **about 47 mm to a sign and 86 mm to a wall** in the reviewed footage. [Field observations](field-evidence/#candidate-55-video-review) · [Candidate 55 package](b53/candidate-55.tgz) · [Layout cards](b53/layouts.json)

The desktop check recounts the short-sign decision, lane lock and park timing from the run records and checks the corresponding Candidate 53 holds. [Reproduction guide](../../REPRODUCE.md)

```sh
python -B tools/experiments/check_short_sign_transfer.py
```

## Open placement coverage

The Open field campaign finished all 64 planned placements over six barrier arrangements and both directions. The final six on the centred island used the identified Open handoff build and finished in 15.49–15.98 s. The individual records preserve the campaign's configuration history. [Open placement ledger](current-field-results.md#open-placement-campaign)
