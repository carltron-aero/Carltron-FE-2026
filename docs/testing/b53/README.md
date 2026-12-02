# International Final Surprise Rule field campaign

Candidate 53 is the application used for the fixed-build campaign. It starts from the physical button, determines the challenge and direction on board, and finds the signs as it drives. Candidate 55 adds a short-sign position check tested in two focused field repeats. [Download Candidate 53](candidate-53.tgz) · [Download Candidate 55](candidate-55.tgz) · [Field launch procedure](#repeat-a-field-start) · [Desktop verification](#verify-the-package-layout-and-result)

## Full Obstacle field campaign

After the [105-run Obstacle validation](../german-final.md), we built International Final layouts around the Surprise Rule. A modified sign has a different height and the opposite visible colour. The controller has to read both to recover the original colour that determines its passing side. This field campaign recorded **32 three-lap finishes with parking across 11 layouts**, for **96 recorded laps**. Two further finishes exercised the control layout. [Full campaign ledger](field-campaign.csv)

## Candidate 53 qualification

We kept the executable package and calibration fixed while changing the layout and starting direction. Candidate 53 completed **19 three-lap drives with parking across 10 layouts**. It finished eight layouts in both directions and two further layouts clockwise. Four clockwise runs recovered from LiDAR hard braking during the departure and went on to complete the mission. [Per-session records and archive digests](runs.csv)

## Full same-build results

| Same-build check | Recorded result |
| --- | ---: |
| Powered sessions | 22 |
| Correct direction among runs that entered the start sequence | 21 / 21 |
| Three-lap drives with onboard parked confirmations | 19 |
| Layouts with a parked finish | 10 |
| Recorded laps and gate locks in the finishes | 57 laps, 228 gate locks |
| Physical trigger to onboard parked | 31.57–72.27 s, median 37.91 s |

Three powered sessions ended before parking. One ended before the start sequence, one ended during a sign hold on Layout 03, and we stopped the counterclockwise Layout 11 run during an observation hold. [Run-by-run results](runs.csv)

## Planned eight-layout block

| Check | Recorded result |
| --- | ---: |
| Physical layouts attempted clockwise and counterclockwise | 8 |
| Directions identified correctly | 16 / 16 |
| Outcomes in the 16 scheduled sessions | 15 parked, 1 operator stop |
| Parked finishes by direction | 8 clockwise, 7 counterclockwise |
| Gate locks across the 15 finishes | 180 |
| Occupied-gate decisions matching the required passing side | 89 / 89 |
| Modified-height sign correctly identified in the detector on completed starts | 15 / 15 |
| Physical trigger to onboard parked | 31.57–59.41 s, median 37.11 s |

The planned block used Layouts 04 through 11. The physical signs included both colours at 50 and 150 mm, and the parking bay occupied two different sides of the mat. The layout cards show the physical arrangements used for this block. [Layout coordinates and signs](layouts.json) · [Every checked occupied gate](occupied-gates.csv)

### Modified-sign decisions

Each completed run in the fixed-build block contributed one decision at a modified sign. The table counts the gate decisions that matched the side required by the sign's original colour. The other 74 checked decisions were at standard-height signs, all on the required side. [Gate records](occupied-gates.csv)

| Visible sign | Original colour | Matching lane decisions |
| --- | --- | ---: |
| 50 mm green | Red | 3 / 3 |
| 50 mm red | Green | 2 / 2 |
| 150 mm green | Red | 6 / 6 |
| 150 mm red | Green | 4 / 4 |

On Layout 07, the 50 mm red sign represented an original green sign and required a left-side pass. The car locked the 40 cm lane clockwise and the 80 cm lane counterclockwise, then completed three laps and parked in **31.57 s** and **38.05 s** respectively. The two lane positions are distances from the outer wall. [Gate decisions](occupied-gates.csv) · [Paired timing records](runs.csv)

We verified passing sides on the field and on video. The gate tally compares each logged lane with the side required by the sign's colour, height and travel direction. Optical Motion Tracking measured 24 correct-side crossings on a separate physical eight-sign course. [Passing-side checks and optical crossing data](../field-evidence/#physical-passing-sides)

![Field cards for eight layouts, with sign height labels, parking bay positions, and B53 times by direction](../../figures/b53-layout-campaign.png)

| Layout | Bay | B53 clockwise to parked | B53 counterclockwise to parked |
| --- | --- | ---: | ---: |
| 04 | South | 34.18 s | 37.11 s |
| 05 | South | 47.62 s | 37.49 s |
| 06 | South | 32.98 s | 33.71 s |
| 07 | South | 31.57 s | 38.05 s |
| 08 | South | 59.41 s | 35.99 s |
| 09 | North | 49.75 s | 33.42 s |
| 10 | North | 36.92 s | 38.82 s |
| 11 | North | 45.50 s | Operator stop |

On the four recovered departures, the car spent 6.14–9.45 s under the brake command and 2.02–3.07 s reversing before it rejoined the route. [Command records](runs.csv)

## Decision and motor timing

We use four intervals to see where time goes while the car is driving. They come from the same physical run archive and share the Pi clock.

| Interval | How we measured it | Recorded result |
| --- | --- | --- |
| Modified-sign observation to gate lock | Matching height and colour report to the lane lock for that sign | 15 decisions, 1.03 s minimum, 1.94 s median |
| Route preview publication to local submission | Upstream preview timestamp to the moment the motion loop submits the selected command | 212 of 67,108 samples exceeded 60 ms, maximum 201.9 ms |
| Authority remaining at the motion check | Deadline minus check time for logged drive requests above 0.01 m/s in magnitude | 67,108 samples, all with time remaining, 34.28 ms minimum |
| Local motor-output update | Local submission to the return of the software hardware-interface call, once per logged nonzero-duty sequence | 34,031 updates, 2.86 ms 95th percentile, 33.1 ms maximum |

The upstream preview gives the motion process a path to follow. A separate authority loop checks the current safety inputs and can issue a fresh lease of up to 60 ms while the preview is still within its own deadline. The motion process checks both deadlines before accepting the command. The oldest preview in this sample was 201.9 ms old at submission. Its safety lease still had 55.68 ms remaining when the motion process checked it. The motor interval ends when the Linux PWM software call returns. [Motor update receipts](motor-update-receipts.csv.gz) · [Recorded sensor and authority signals](signals/)

## Verify the package, layout and result

Run the following command using Python 3.12 from the journal root. The command needs the repository files and does not connect to the robot.

```sh
python -B tools/experiments/check_b53_campaign.py
```

The checker counts the three-lap finishes with parking from the full campaign ledger. For the archived runs with full records, it matches the application files, detector calibration and native library fingerprints, and confirms automatic mode and direction in the saved launcher arguments. It compares each logged gate decision with the passing side required by the layout and direction. Add `--export-to PATH` to write fresh per-run and gate tables. [Verification source](../../../tools/experiments/check_b53_campaign.py) · [Package, layout and run fingerprints](inventory.json)

The [run records](signals/) retain the original archive checksum, run receipt, startup and direction timestamps, relevant launcher settings, gate locks, command timing and height detections. If you have the full sensor archives, `--archive-root PATH` verifies their original SHA-256 digests. The [desktop profile and controller check](../../../REPRODUCE.md#check-the-competition-application-on-a-desktop) extracts either package and exercises nine common scenarios, plus two checks specific to the Candidate 55 short-sign resolver. [Candidate 55 paired field results](../combined-field-release.md#resolving-one-short-sign-assigned-to-two-positions)

## Repeat a field start

1. Follow the [Pi installation](../../../config/pi5/README.md), including the [depth serial mapping](../../../config/pi5/README.md#depth-devices-for-the-recorded-obstacle-packages) if you are fitting replacement sensors. Stop any active controller so the extracted package has exclusive access to the sensors and outputs. Extract [Candidate 53](candidate-53.tgz) for the campaign settings or [Candidate 55](candidate-55.tgz) for the short-sign repeats into a clean directory. Check the `combined-manifest.json` fingerprint against the [package inventory](inventory.json).
2. Set the 3 m field, island, parking dividers and sign positions from the [layout card](layouts.json). In the card, `x` increases east and `y` north from the southwest corner. Height is in millimetres and the visible colour is the one to place. Start in the bay facing the direction listed for that card. Both directions use the same physical layout.
3. Use the same software flags for every layout. From the extracted package folder on the Pi, set `ROBOT_VENV` to the Python environment created by the installation guide. With drive outputs disconnected, first check startup by replacing `--check` with `--stationary`. For a field run, remove `--check` and wait for the ready indication before pressing the start button. The run freezes its own start pose and direction. Keep the newly printed recording folder with the layout ID and direction written alongside it.

```bash
source /opt/ros/jazzy/setup.bash
source "${ROBOT_VENV:?Set ROBOT_VENV to the path of the robot Python environment}/bin/activate"
export PYTHONPATH="/usr/local/lib/python3/dist-packages:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="/usr/local/lib/aarch64-linux-gnu:/usr/local/lib:${LD_LIBRARY_PATH:-}"
python -B tools/measurement/run_combined_competition.py --check \
  --obstacle-fast-straights --obstacle-short-seat-rgb --obstacle-volume-clearance \
  --obstacle-rolling-observation --obstacle-rolling-preview \
  --obstacle-record-mib 2048 --qualification-speed-cap 1.4 --recordings "$PWD/runs"
```

The command above uses the Candidate 53 settings. For Candidate 55, add `--obstacle-short-seat-resolution` to the preflight, stationary check and field invocation. The preflight should report `obstacle_short_seat_resolution: true`, automatic mode and direction, and a physical start. Use Layout 03 clockwise or Layout 11 counterclockwise for the recorded comparisons.

In the archived full capture, the recorder allows up to 2,048 MiB per start for the additional Obstacle input stream. Use a writable recording drive with space for the raw sensors and logs. Use the [rebuild calibration procedure](../../operations/rebuild-and-acceptance.md#depth-and-fisheye-calibration) to refit the floor models and recheck image alignment after replacing a camera or refitting its mount. The test read the primary OTOS for control and recorded the second sensor separately. [Pi preflight settings](inventory.json) · [Floor sensor comparison](../otos-pair/)
