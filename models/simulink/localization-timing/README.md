# LiDAR timing and the pose used for steering

The LiDAR builds one scan over many beam measurements. The package arrives after those measurements. The robot needs a position for steering while it is already farther along the course. We use the scan fit as an absolute reference and propagate it to the steering pose time with OTOS odometry. To do that, we need to know when the fit represents the robot. At 0.70 m/s, a 34 ms timing error already corresponds to about 24 mm of motion.

## Isolating the timestamp

A change to the original clock path also changes what the production estimator can deskew and accept. To isolate the propagation effect, we rebuilt the timestamp handoff in MATLAB and Simulink for four recorded competition-software drives. Each comparison uses the **same accepted LiDAR map fit**, the same recorded completion time, and the same admitted OTOS trajectory. We compared holding the fit still, propagating it from a timestamp 34 ms late, and propagating it from the physical beam midpoint. A late epoch beyond scan receipt is capped at receipt, as in the earlier timing path.

MATLAB paired each accepted fit with a unique raw sweep using the first-beam header, beam interval and scan size. We retained the paired fit when its reported epoch agreed to within 0.75 ms and the two recorded receipt times differed by at most 35 ms. Simulink evaluates a fixed frame transform at each eligible steering tick. It carries local motion from the indicated map epoch to the same OTOS sample used by the controller. The input lookup uses only map fits completed and OTOS samples received by the decision. Optical Motion Tracking enters after the estimates have been written. A fixed correction over this short interval does not reproduce the production filter's blending or fallback. [Editable Simulink model](results/carltron_recorded_localization.slx) · [MATLAB replay and score](runRecordedLocalization.m)

All **12,196 fast steering ticks** from navigation to the final lane stop entered the coverage check. We reconstructed **12,039** of them. The other 157 lacked a qualified current map fit, the exact recorded local source, or continuous local odometry around the fit. A single late or unmatched scan cannot qualify a pose from future data. Startup, parking, and ticks without a fast steering pose are outside the primary comparison. We compare each estimate with a nearby optical frame on the exact same time basis, within 22 ms of its recorded pose time. The camera also has registration and exposure-time uncertainty. [Coverage and exclusions](results/coverage.csv)

![Matched Camera 2 errors and sensitivity to the optical alignment on four recorded missions](localization-comparison.png)

| Physical recording | Common Camera 2 frames | Hold fit median | +34 ms median / P95 | Beam midpoint median / P95 | Live steering median / P95 |
| --- | ---: | ---: | ---: | ---: | ---: |
| `c4a32` | 454 | 65.4 mm | 23.3 / 37.2 mm | **7.5 / 16.6 mm** | 7.6 / 16.6 mm |
| `2cf37` | 255 | 65.1 mm | 22.9 / 39.1 mm | **10.4 / 20.8 mm** | 10.8 / 20.7 mm |
| `b5c4d` | 268 | 63.7 mm | 20.4 / 40.7 mm | **11.0 / 25.1 mm** | 11.2 / 23.7 mm |
| `2225a` | 258 | 62.4 mm | 21.8 / 37.7 mm | **9.5 / 22.7 mm** | 10.6 / 22.2 mm |

Using the physical midpoint lowered median error on every drive. Shifting the optical clock by −10 ms or +10 ms retained the direction of the result, with a smallest median gain of 2.7 mm under those shifts. On `2225a`, Camera 1 independently gave 23.2 mm versus 9.0 mm on 149 common frames. Camera 1 and Camera 2 are scored separately. A frame count describes reference coverage, and repeated frames within a run do not constitute independent trials. [Per-camera scores and timestamp shifts](results/localization-summary.csv)

## From the model to the robot

The same engineering decision had been tested separately on the Raspberry Pi using recorded moving trajectories and memory-only actuator outputs. In that comparison the original beam clock was used inside the actual production estimator. Its position error at steering improved on all three source runs, for example from 31.2 to 9.8 mm at the median and from 49.1 to 24.6 mm at P95 on `0a7df`. We retained the native beam clock on the subsequent field builds, including the four drives above. The Simulink analysis isolates one mechanism behind that decision. The logged steering column shows the actual estimator output on those drives, which remains useful when optically measured.

### A case the clock change could not explain

In `c4a32` an optical-flow quality warning began around 39.34 s. Several seconds later, the published fusion position disagreed with the optical reference by as much as 65 mm. Where visible in that later window, the accepted absolute scan fits were within 8 mm of the reference. The fast-steering comparison covers only two optical frames between 41.29 s and 44.17 s. The larger disagreement is from a separate set of 13 published-pose comparisons. The figure marks those comparisons separately and leaves the missing intervals open. We treat propagation, publication and qualification as separate checks because a good map fit alone does not establish a good control pose.

![Archived steering input age, optical comparisons, and published fusion disagreement during the OTOS warning and recovery](localization-warning.png)

## Reproduction

In MATLAB R2026b with Simulink, run this from the extracted folder. The destination can be any new writable folder.

```matlab
runRecordedLocalization(pwd, fullfile(tempdir, "carltron-lidar-timing"));
```

The model is also directly executable with its embedded replay input matrix. The [input fixture](mission-inputs.json) preserves real map epochs, completion times, admitted odometry and the selected steering sample. The [separate reference](optical-reference.json) records the calibrated camera readings. The runner writes forecasts before reading optical observations. The Simulink model counts recorded event rows. The actual times used in the comparison are preserved in the fixture and the estimate table. [Independent cross-check](results/independent-check.json)
