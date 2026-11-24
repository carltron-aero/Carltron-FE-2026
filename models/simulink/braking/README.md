# Modeling full braking during parking

We use a duty-to-speed model to choose motor output on the approach to the parking bay. When the controller commands zero effective Drive/Brake duty, the bridge applies full braking. The rolling model was fitted at positive duty, so we compared its zero-duty forecast with a model fitted directly to brake transitions. A separate camera comparison then tested whether the model that followed the onboard speed most closely also predicted physical travel better.

## Fitting and testing the brake response

We matched completed motor PWM writes to longitudinal OTOS velocity on the robot clock. We selected forward approaches with a preceding positive drive command, small steering input and at least 120 ms of uninterrupted full braking. The native OTOS samples were interpolated to a 5 ms grid. The [fixture](brake-response/data/brake-fixture.json) records the limits, exclusions and source identifiers.

MATLAB compared constant deceleration, speed-proportional deceleration and a model with both terms and a fitted delay. We held out entire campaigns during model selection so that stops from the same test session stayed together. The selected model holds speed for 15 ms, then applies `dv/dt = −(a + bv)` until speed reaches zero. The delay describes the observed actuator and measurement chain together. We fitted the final coefficients on 87 stops from 21 campaigns and reserved 23 stops from six other campaigns for evaluation. We then used Simulink to check the two forecasts on the same time grid and starting speed.

| Held-out result over 120 ms | Rolling model at zero duty | Fitted brake model |
| --- | ---: | ---: |
| RMS speed error against OTOS, 21 stops at 0.154–0.198 m/s | 0.077 m/s | 0.024 m/s |
| Median absolute travel error against integrated OTOS, same 21 stops | 5.47 mm | 0.18 mm |
| Median absolute travel error against integrated OTOS, two faster stops at 0.584–0.591 m/s | 1.28 mm | 1.82 mm |

![One held-out brake speed trace and the forecast travel for all 23 held-out stops compared with travel integrated from OTOS](brake-response/results/full-brake-response.png)

*Left, one held-out stop. Right, travel derived from OTOS and the two forecasts on all 23 held-out stops. The crosses lie outside the calibration speed range.*

The fit improved agreement with OTOS in the terminal parking speed range. Travel in this table is the integral of nonnegative OTOS velocity. Errors in the timing or scale of that sensor can still affect the travel estimate.

## Checking physical travel

We kept the forecasts fixed and used Optical Motion Tracking to estimate longitudinal displacement over the same 120 ms. Four stops from three campaigns had enough Camera 2 observations at the nominal time alignment. For those four stops, the rolling and fitted models gave median absolute travel errors of 1.8 and 3.8 mm respectively. Querying the camera positions 10 ms later changed those errors to 3.9 and 1.5 mm on the **same stops**.

![Optical travel error for the same stops at each tested camera reference offset](optical-brake/timing-sensitivity.png)

*The left panel holds the four cases fixed across −10, 0 and +10 ms. The right panel uses the two stops with sufficient coverage across the full ±20 ms check.*

This reversal leaves the physical travel comparison unresolved. We use the fitted response for low-speed simulation and keep both forecasts when assessing clearance. The held-out stops used sustained braking. Brief corrective pulses and the effect of a changed controller on the physical stopping pose require separate tests. [Physical parking and lane-stop analysis](../../../docs/testing/parallel-parking.md#a-missed-lane-stop)

## Reproducing the study

The [editable Simulink model](brake-response/results/parking_full_brake_response.slx) uses the two forecasts at the same starting speed. Its archived native run matched all 25 samples of the MATLAB forecasts. In MATLAB and Simulink R2026b, run from the repository root.

```matlab
study = fullfile(pwd, "models", "simulink", "braking");
brake = fullfile(study, "brake-response");
optical = fullfile(study, "optical-brake");
addpath(fullfile(brake, "src"), fullfile(optical, "src"));
open_system(fullfile(brake, "results", "parking_full_brake_response.slx"));
```

To refit and regenerate the native model, close the preview first. Use a temporary copy of the data so the saved checksums continue to identify the original results.

```matlab
close_system("parking_full_brake_response", 0);
scratch = string(tempname);
mkdir(scratch);
copyfile(fullfile(brake, "data"), fullfile(scratch, "data"));
scores = runFullBrakeStudy(scratch);
report = runOpticalBrakeCheck(optical, brake, fullfile(scratch, "optical-recheck.json"));
```

The optical check above uses the archived forecasts. This keeps the forecasts fixed when evaluating the effect of shifting the camera reference. To verify that calculation against the saved MATLAB results with Python 3.12, run from this study's directory.

```bash
python optical-brake/src/verify_optical_brake_check.py optical-brake brake-response optical-brake/optical-brake-check.json
```

The archived [fit and validation scores](brake-response/results/brake-scores.json), [per-stop optical results](optical-brake/optical-brake-check.json) and [file hashes](SHA256SUMS.txt) identify the exact inputs and results. Team Carltron recorded the robot data and developed the competition software. The offline models, verification tools and accompanying report were prepared with AI assistance from that work.
