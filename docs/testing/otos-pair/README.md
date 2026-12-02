# Paired floor-sensor speeds on Layout 01

The two records come from the powered Candidate 53 Obstacle runs on Layout 01, one in each direction. The primary supplied the control input. The secondary was recorded on bus 3. Neither the speed ratio nor agreement between the two sensors is a reference measurement of the car's pose.

| Direction | Field receipt | Matched measurements and source digests |
| --- | --- | --- |
| Clockwise | `obstacle-validation-20261202T095615Z-01-CW.TsYoqK` | [CSV.gz](cw.csv.gz) · [Provenance](cw-provenance.json) |
| Counterclockwise | `obstacle-validation-20261202T101032Z-01-CCW.jpcDlv` | [CSV.gz](ccw.csv.gz) · [Provenance](ccw-provenance.json) |

The source archives contain the native acquisition chunks and the secondary read-only I²C diagnostic. For each admitted primary OTOS reading above 0.2 m/s, the exported row records the closest secondary sample within 25 ms on the shared Pi monotonic clock. The table in the journal further restricts the gap to 8 ms and the absolute yaw rate from both sensors to 20°/s. A negative time gap means the secondary read completed first. The speeds are Euclidean magnitudes of each sensor's saved planar velocity. There is no fitted scale or spatial resampling. The source digests identify the unmodified acquisition chunks and complete secondary streams from which the export was reduced. [Field build receipts](../data/combined-obstacle-qualification.json)

From the journal root, run `python -B tools/experiments/check_otos_pair.py` to apply the tighter filters and recount the median speed ratios and readings below half the primary speed. [Back to the field evidence](../combined-field-release.md#checking-the-second-floor-sensor-at-race-pace)
