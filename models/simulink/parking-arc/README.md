# Reverse parking arc model

We work back from the desired parked pose to find where the final reverse turn should begin. The axle displacement through a turn depends on the steering direction and magnitude. Small changes at that endpoint also affect how much room the outside corners of the body have in the bay. The [parking trials](../../../docs/testing/parallel-parking.md#calibrating-the-final-reverse-arc) show how this model informed the steering choice.

The model evaluates a planar, constant-curvature reverse arc from a known rear-axle pose. Its input uses the commanded heading change and a radius for each signed steering setting. A forward and a left offset, both expressed in the starting vehicle frame, correct the predicted endpoint. The offsets are applied at the endpoint. The simulated arc does not use those offsets to deform the intervening path.

## Physical comparison

We derived the endpoint offsets from v34 and the steering-to-radius variation from v35–v37. The [fixture](data/arc-geometry-fixture.json) keeps the pilot parameters fixed for the 16 scored v38 arcs and 12 scored v39 arcs. Each forecast uses the same observed starting pose and commanded final heading for that trial. We measure the planar distance from each predicted endpoint to the settled Camera 2 position, with both expressed in the starting axle frame. The fixture records one additional attempt that stopped on `tracking_stale` before reaching an endpoint.

The saved Simulink run reproduces all 140 logged steering costs and the 28 logged endpoint forecasts. That checks the equations and their implementation. The test of their physical value is the separate comparison with the settled optical endpoints. Fixed-marker holdout RMS was about 7.2 mm and the optical endpoint spreads ranged from about 0.7 to 4.5 mm. The model-error comparison uses the same optical observations for all three forecasts and describes relative motion within these campaigns.

The pilot used a 109.9 mm radius as its fixed-setting anchor and varied the radius around that value. The later planner uses fixed steering magnitudes of 0.80, with measured radii of 107.9 mm at negative and 109.6 mm at positive steering. It carries the directional endpoint offsets into the staging calculation. The wider parking tests assess the full body against virtual boundaries separately.

## Reproduction

Open the [saved Simulink model](results/reverse_arc_endpoint_geometry.slx) in R2026b. The default inputs reproduce the v38 positive-steering example. The independent axis is arc progress from 0 to 1. Each output column corresponds to one of the five steering settings, followed by the symmetric comparison.

From this directory, recreate the model and recalculate the archived cases in MATLAB with Simulink R2026b.

```matlab
addpath('src')
runArcGeometryStudy(string(pwd))
```

The [study runner](src/runArcGeometryStudy.m) writes the recreated model, result JSON and example trajectory under `reproduced/`. The [model builder](src/buildReverseArcGeometry.m) uses stock Simulink blocks. To check the published results independently or redraw the figure, use Python 3.12 with Matplotlib for the plot.

```bash
python src/verify_arc_geometry.py .
python src/plot_arc_geometry.py . arc-geometry.svg
```

The [saved results](results/arc-geometry-results.json) retain the error for each forecast and both members of every measured steering pair. The [example trace](results/example-arc.csv) is the model's geometric path before the endpoint offset. The fixture includes the source hashes and optical calibration IDs. The offline model and analysis were prepared with AI assistance using Team Carltron's measurements.
