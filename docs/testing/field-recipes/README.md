# Field layouts and run records

The field dimensions, vehicle positions and elapsed times below match the challenge films. Times start at the first authorised drive command. Each run record includes the effective launch settings and the checksums of its recording archive and run manifest. [Live-field commissioning](../../setup.md#commissioning-on-a-live-field) · [West-bay reference procedure](../../setup.md#repeating-the-unloaded-west-bay-trial)

| Run | Field layout | Measured result |
| --- | --- | --- |
| Open film `fdd7e` | Clockwise around a 1.40 m island spanning 0.60 to 2.00 m on both axes. | Eight stationary LiDAR fits locate the rear axle. The three lap gates arrive at 6.29, 12.07 and 17.95 s, with the stop confirmed at 18.30 s. [Launch settings, wall fits and timing](fdd7e.json) |
| Obstacle film `a1616` | Six physical traffic signs and bay dividers. | Onboard localisation and control through three laps and a parallel park in 37.48 s. [Launch settings, field placements and timing](a1616.json) |
| Obstacle repeat `8eb24` | The same six-sign layout. | Three laps and a parallel park in 40.09 s. [Launch settings, field placements and timing](8eb24.json) |

Positions use the lower-left corner of the 3 m mat as the origin. For the Open run, place the rear-axle midpoint near (2.475, 1.220) m with the nose pointing toward decreasing Y. The recorded speed request was 1.24 m/s. For the Obstacle layout, the right-wall bay start is near (2.870, 1.943) m with the nose pointing toward decreasing Y. The Obstacle trials requested up to 0.95 m/s. Start supervised commissioning with its own limits and verify calibration before comparing times.

| Obstacle sign | Centre (X, Y), mm | Physical colour and height | Required passing side |
| --- | --- | --- | --- |
| A | 2400, 1500 | Green, 100 mm | Left |
| B | 2000, 400 | Red, 100 mm | Right |
| C | 1000, 600 | Green, 100 mm | Left |
| D | 600, 1500 | Red, 100 mm | Right |
| E | 1000, 2400 | Red, 100 mm | Right |
| F | 2000, 2400 | Red, 50 mm | Left |

From the repository root, run `python -B tools/experiments/reproduce.py` with Python 3.12. It checks the three elapsed times against the corresponding evidence summaries. For an individual configuration, open the linked JSON and inspect `recorded_arguments`, `start_pose` and `competition_profile`.
