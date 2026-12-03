# Field observations and measurement checks

## Physical passing sides

We checked actual passing sides and visually inspected clearance during the Candidate 53 campaign, both trackside and on video. The [numerical gate tally](../b53/) compares the onboard lane decisions with the field cards.

On a physical eight-sign course with four modified signs, Optical Motion Tracking confirmed all **24 crossings** on the required side. The smallest axle-to-sign lateral offset at a crossing was **165 mm**. To see how that translates to body clearance, we placed the chassis outline at each of the **224 recorded positions and headings**. The smallest sampled gap between the outline and any sign's nominal 50 mm square footprint was **41 mm**. [Body outline, headings and per-sign results](optical-body-clearance.json)

The [optical samples](optical-poses.csv) retain the measured times and rear-axle positions. The [crossing record](optical-crossings.json) identifies each sign plane, lap and the two neighbouring samples. We interpolate the position at the plane and compare its signed offset with the required side. Positive offsets point toward the outer wall. The two samples in each bracket are within 0.30 s.

## Candidate 55 video review

The field footage showed the car passing on the required side in both short-sign repeats, with the bay dividers installed. Using fixed field markers as a scale reference, we estimated minimum body clearances of **about 47 mm to the signs and 86 mm to the walls**. The team retains that footage in its field archive. [Layout cards and recorded lane locks](../combined-field-release.md#resolving-one-short-sign-assigned-to-two-positions)

We also checked the onboard path against the physical layout. At each sign, we found the two neighbouring rear-axle estimates that straddled its centre line in the direction of travel. Interpolating between them gave the crossing position. Each run contributed three complete laps of seven signs, with the required passing side at **all 42 reconstructed crossings**. The longest interval between estimates at a crossing was 26 ms. [Per-crossing records and pose samples](candidate55/)

| Layout | Correct-side crossings | Smallest sampled sign gap | Smallest sampled track-wall gap |
| --- | ---: | ---: | ---: |
| 03 clockwise | 21 of 21 | 43 mm | 134 mm |
| 11 counterclockwise | 21 of 21 | 47 mm | 118 mm |

These sampled gaps use the archived chassis outline, onboard positions and nominal field geometry from navigation handoff through the third-lap lane stop. The track-wall column takes the smaller gap to the outer walls or the central barrier. The published results also give separate estimates for the parking dividers from the parking controller's pose records. [Recompute the clearances and crossings](candidate55/)

## Pack voltage during the Open block

We measured about **8.4 V per LP-E6 pack at power-on and 6.6 V per pack at shutdown**, after roughly three hours. The team also spot-checked voltage during the session and observed a gradual decline. The two packs are in series, giving measured endpoints of about **16.8 V and 13.2 V**. The timing logs put the 16 starts on the 1.4 m island at **87.7–126.1 minutes** of Pi uptime.

Linear interpolation between the measured endpoints gives an estimated series voltage of **about 15.1 V at the first start and 14.3 V at the last**. This session-level estimate lets us compare the recorded duty and speed for starts earlier and later in the same discharge.

| Comparison | Clockwise | Counterclockwise |
| --- | ---: | ---: |
| Median applied duty, early to late | 71.2% → 76.0% | 73.5% → 75.2% |
| Change in matched corner-entry speed | −0.07 m/s | −0.02 m/s |

[Per-start uptime, estimate and drive data](open-power-runs.csv) · [Measured endpoints, model and source digests](open-power.json) · [Full matched Open comparison](../current-field-results.md#pack-voltage-and-open-drive-response)

From the journal root, use Python 3.12 to recompute the voltage estimates, duty medians, signed crossings and sampled body clearance.

```sh
python -B tools/experiments/check_field_context.py
```

## Open power session continuity

We used the 16 logged starts on the 1.4 m island to check whether the Pi and LiDAR kept working as motor duty rose during battery discharge. All 16 logs include the third-lap stop. Subtracting Pi uptime from each process start time gives inferred boot times within 0.72 s of one another, consistent with one boot. The median of the rolling three-second LiDAR arrival rate, calculated separately over the navigation portion of each drive, is 15.3 sweeps/s for all 16.

[Start and stop records](stop-and-boot.csv) · [3,203 navigation samples](navigation-lidar-samples.csv) · [Offline check](../../../REPRODUCE.md#check-the-published-results-on-a-desktop)

The start and stop file gives the original process wall time and uptime, the stop timestamp, the first source row marked `free_done` with a recorded final-lap stop time, and the original drive CSV's SHA-256. The navigation extract retains the source rows and rolling rates used for the medians. Source row 1 is the first data record after the header.
