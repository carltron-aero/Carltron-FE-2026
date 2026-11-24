# The parking launch motion gate

In the later parking approach trials, the first baseline launch took 0.592 s to travel 5 mm in Optical Motion Tracking. The duty-ramp model predicted 1.436 s. Its input assumed the controller stayed in acquisition until the fitted duty threshold. The controller had already switched to speed regulation at 0.303 s with 7.4% requested duty. We replayed the gate that made that decision. [Transfer study](../launch-transfer/README.md) · [Simulink ramp model](../launch-simulink/README.md)

The archived baseline controller requires forward speed above 10 mm/s and more than 0.5 mm of progress along the field X axis. We projected the logged field velocity onto the vehicle heading to recover the speed input. We used X at the first logged tick as the origin because the controller's separate resting-pose reading is absent from the sample log. The replay found the recorded switch tick in **all five baseline starts**, including the retries. It did so at the measured first-tick origin and with the origin shifted ±0.10 mm. These shifts test the calculation's sensitivity and do not establish the origin's accuracy. All three preload starts are included for timing context. Their gate reads a separate local OTOS pose and velocity that were not captured in these rows.

![Archived onboard speed and optical travel during the earliest baseline switch](launch-gate.png)

The first baseline start crossed the speed gate at **12.5 mm/s**, then fell to **1.1 mm/s** on the next controller tick. The optical 5 mm criterion followed the switch by **289 ms**, or **254–324 ms** under the tested ±35 ms camera timestamp shifts. In the other seven starts, the nominal difference between the logged switch and the same optical criterion ranged from **−7 to +47 ms**. The optical criterion detects a measurable displacement and leaves smaller motion unresolved.

Requiring two consecutive qualifying poses with distinct estimator timestamps defers the first switch by **288 ms** and the other four baseline switches by **18–19 ms** on the recorded inputs. This separates an isolated crossing from sustained estimated motion in this dataset. A different gate would also change the PWM ramp and the resulting sensor readings. The replay gives a candidate for a physical test of launch time and stop accuracy, without predicting those effects or changing the installed controller. [All eight results and completion flags](gate-results.json)

## Reproduction

From the model directory, run the following in MATLAB. The function reads the archived pose inputs and uses phase labels only to check its output. The optical time uses the first of two consecutive detections at or above 5 mm along the lane, with no more than 100 ms between frames. Command time starts at the first logged approach tick.

```matlab
runRecordedStudies("parking-launch");
```

The [fixture](data/gate-fixture.json) retains tick time, pose time, X, heading and both velocity components for each launch. Its exporter matched the raw log and controller package hashes to the [transfer fixture](../launch-transfer/data/transfer-fixture.json), then checked the overlapping recorded inputs row by row. The [figure generator](src/plot_parking_launch_gate.py) reads the result alongside both fixtures. The shaded interval illustrates the optical timestamp perturbation.
