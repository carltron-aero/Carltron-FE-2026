# LiDAR support age during the three laps

A scan can arrive on time and still wait before the software accepts a pose correction. Steering uses the age of the most recent accepted correction, measured from the LiDAR beam midpoint. The lap policy asks DriveBase to coast from 200 ms of age and rejects support at 300 ms. An independent watchdog expires at 60 ms if the safety snapshot supporting an actuation authorization is too old.

## What happened on the car

We kept the configured route fixed for both drives to compare the processing workload. Both used a 0.90 m/s ceiling, a 100 Hz motion loop, onboard and external recording, and added processing at 37.5 Hz for the image worker and 25 Hz for paired depth fixtures. The second drive disabled the encoder edge reader, its decoder and its velocity estimator. Steering and speed feedback used OTOS during the laps. Both drives completed three laps and parked on the first final turn.

| Recorded measure | Encoder on, `a0f5a` | Encoder off, `38e16` |
| --- | ---: | ---: |
| Median interval between scans arriving | 66.8 ms | 66.6 ms |
| Scan receipt to fitter submission, P95 | 85.3 ms | 12.8 ms |
| Scan receipt to accepted correction, P95 | 155.9 ms | 56.4 ms |
| LiDAR correction age at steering, P95 | 227.6 ms | 143.3 ms |
| Recorded lap coast requests | 389 | 0 |
| Median lap speed from onboard feedback | 0.693 m/s | 0.702 m/s |
| Three-lap time | 34.62 s | 28.00 s |
| Departure to parked | 50.39 s | 40.94 s |

![Speed, original plan age, LiDAR age and watchdog age across both recorded drives](encoder-field-comparison.png)

The encoder-on drive braked several times in response to other quality or deadline checks even though no available lap sample crossed the 300 ms map-age boundary. One 60 ms watchdog expiry occurred during the third lap with the encoder on. The encoder-off drive had one expiry during the stationary lane-stop settle. This is one sequential pair. It motivated keeping the encoder off for this OTOS-based test configuration and looking for delays in the software before changing the scan rate. An earlier motor-inhibited Pi replay of the encoder-on tape gave 139.7 ms P95 map age, against 227.6 ms on the car. That replay substituted sensor readers and actuator writes and did not reproduce the live encoder edge load or optical service.

## What the Simulink replay checks

The [editable model](results/carltron_mission_timing.slx) receives the recorded map age and safety snapshot age from each saved row. It evaluates the observed map age, the same age reported 34 ms younger, and the same age with an extra 100 ms of delay. The last two inputs test how much the model depends on the measurement clock and the processing delay. Missing map ages remain unavailable in all three cases. The snapshot-age threshold is evaluated independently and is unaffected by those changes.

| Lap prediction | Encoder on, `a0f5a` | Encoder off, `38e16` |
| --- | ---: | ---: |
| Lap ticks with known map age | 3,291 of 3,460 | 2,778 of 2,800 |
| Recorded map age · coast / brake ticks | 389 / 0 | 0 / 0 |
| Same corrections appear 34 ms younger · coast / brake ticks | 134 / 0 | 0 / 0 |
| Extra 100 ms of delay · coast / brake ticks | 2,523 / 389 | 1,755 / 0 |

Every observed lap coast request agrees with the nominal age classification. Gap samples are counted in the coverage table and have no inferred age. The model does not re-run fitting or simulate a different trajectory. Its brake column reports only the map-age criterion and its snapshot-age flag reports samples above threshold, so neither directly counts logged brake events or watchdog episodes. The real motion owner also checks pose qualification, command authorization and clearance.

## Reproduction

In MATLAB R2026b with Simulink, run this from the [model directory](../).

```matlab
results = runRecordedStudies("mission-timing");
```

The runner writes a copy of the model, a [per-tick comparison](results/timing-predictions.csv) and a [summary](results/timing-summary.csv). It checks the exact 200, 300 and 60 ms boundaries, just-below cases and missing inputs. The solver advances through rows while their real times remain in the [recorded fixture](timing.csv). [Export source](export_timing_fixture.py) · [Original file hashes and phase boundaries](provenance.json) · [Independent check](check_timing_results.py)
