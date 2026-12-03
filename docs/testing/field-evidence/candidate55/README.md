# Candidate 55 crossing records

These are the two seven-sign races on Layout 03 clockwise and Layout 11 counterclockwise. Each recorded three laps and ended with onboard parking confirmation. The archived pose topics give the estimated position and heading of the rear axle, based on the car's LiDAR and odometry. The records cover the course from navigation handoff to the lane stop.

- [Results and sample references](geometry_results.json) give the signed axle offset and the two sample numbers at each sign crossing, with the expected side taken from the physical layout card.
- [Geometry and source fingerprints](geometry_inputs.json) identify the package, calibration, layout card, body outline, Pi timing and original recording digests.
- The compressed pose files retain the original pose-topic records from the two runs. The parking-owner exports keep the consecutive command rows used to estimate clearance to the physical dividers. The car uses separate pose sources while parking and while following the lap.

For each of the seven signs, the check finds the two saved axle positions immediately before and after the car draws level with the sign. It interpolates the axle position at that point and compares the passing side with the layout card. Run the check from the repository root with Python 3.12. Expect **21 of 21 crossings on the required side in each run**, one crossing per sign per lap. The command also uses the exact archived body outline to check sampled clearance. Use `--json` for the derived per-sign and parking rows.

~~~sh
python -B tools/experiments/check_candidate55_geometry.py
~~~

[Field observations and reconstruction method](../#candidate-55-video-review)
